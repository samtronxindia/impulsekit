// A liquid as a cloud of particles.
//
// THE IDEA. Water is (nearly) incompressible: squeeze it here and it has to go there. So every
// particle gets one constraint, "the density around me is at most the rest density":
//
//     C(i) = density(i) / restDensity − 1  ≤  0
//
// That has the same form as a contact between rigid bodies ("the overlap is at most zero"), and it
// is solved the same way here: an impulse λ(i) ≥ 0 per constraint, which we call pressure, found by
// iterating, with last step's answer as the first guess (warm starting). A particle under pressure
// pushes its neighbors away. A particle at the surface has density to spare, so its λ is zero.
//
// WHERE IT COMES FROM. Density from a smoothing kernel is Smoothed Particle Hydrodynamics (Gingold &
// Monaghan 1977). One density constraint per particle is Position Based Fluids (Macklin & Müller,
// "Position Based Fluids", 2013). PBF moves positions and starts from zero in every step, so a deep
// pool needs very many iterations or it compresses like a spring. We solve for velocities instead,
// as in "Implicit Incompressible SPH" (Ihmsen et al. 2014), because pressures then carry over from
// step to step and the bottom of a still pool learns once how much water it carries. Position error is
// fed back softly, the "soft step" that the rigid solver uses too (Catto, "Solver2D", 2024).
//
// ONE SUBSTEP
//   1. sort        particles by grid cell, so neighbors in space are neighbors in memory   FluidGrid
//   2. walls       find shapes near each particle and the density they stand for           FluidBoundary
//   3. assemble    neighbors, densities, viscosity, surface tension, warm start            FluidSolver
//   4. solve       a few Jacobi iterations on λ, pushing particles and bodies              FluidSolver
//   5. advect      move, swept against the shapes so nothing leaks                         FluidBoundary
//
// Every loop over particles reads the old values and writes only its own slot (Jacobi style). It costs
// some convergence compared with Gauss-Seidel, but the loops can run on all cores and still give the same
// bits for any number of threads.

/// A liquid made of particles that pushes on rigid bodies and is pushed back.
public final class ParticleFluid {
    public struct Config: Sendable, Equatable {
        /// Distance between particles at rest, in meters.
        public var spacing: Float = 0.1
        /// kg/m², comparable with shape densities: lighter shapes float.
        public var density: Float = 1
        /// 0 is thin like water; 1 is thick like honey.
        public var viscosity: Float = 0.05
        /// Clumping at free surfaces, 0...1.
        public var surfaceTension: Float = 0.1
        public var maxParticles = 20_000
        public init() {}
    }
    /// May change at any time. A new spacing is approached over a few steps, so that live water swells instead of exploding.
    public var config = Config()
    public var count: Int { pos.count }
    /// Valid until the next step or edit. `velocities[i]` belongs to `positions[i]`; order changes between steps.
    public var positions: UnsafeBufferPointer<Vec2> { UnsafeBufferPointer(start: pos.ptr, count: pos.count) }
    public var velocities: UnsafeBufferPointer<Vec2> { UnsafeBufferPointer(start: vel.ptr, count: pos.count) }
    /// A free tag per particle, for coloring.
    public var tags: UnsafeBufferPointer<UInt8> { UnsafeBufferPointer(start: tag.ptr, count: pos.count) }
    /// Pressure at particle `i` in N/m (2D), for coloring. In still water it is density · gravity · depth.
    ///
    /// λ is the multiplier of the constraint C. Squeezing the liquid by d ln ρ costs the work pressure · area · d ln ρ on one side
    /// and mass · λ/h · dC on the other. Equate them.
    public func pressure(_ i: Int) -> Float {
        guard i >= 0, i < count, solvedSubstep > 0 else { return 0 }
        return solvedConfig.density * kernel.sensitivity * lambda[i] / solvedSubstep
    }
    /// True while the liquid lies still and costs next to nothing.
    public private(set) var isAsleep = false

    // MARK: Per-particle state, all in the same order
    var pos = Buffer<Vec2>(), vel = Buffer<Vec2>(), tag = Buffer<UInt8>()
    /// Accumulated pressure impulse per unit of particle mass (see FluidSolver).
    var lambda = Buffer<Float>()
    // Targets for reordering. Swapped with the above.
    var pos2 = Buffer<Vec2>(), vel2 = Buffer<Vec2>(), tag2 = Buffer<UInt8>(), lambda2 = Buffer<Float>()

    // MARK: Per-particle scratch, rebuilt in every substep
    /// C(i), positive when squeezed.
    let error = Buffer<Float>()
    /// Σ ∇w(ij): how the density of i changes when i itself moves.
    let gradient = Buffer<Vec2>()
    let invDiagonal = Buffer<Float>()
    /// Change of λ in the current iteration.
    let delta = Buffer<Float>()
    let neighborCount = Buffer<Int32>()
    /// `Kernel.maxNeighbors` slots per particle.
    let neighborIndex = Buffer<Int32>()
    let neighborGradient = Buffer<Vec2>()

    var grid = FluidGrid()
    var walls = FluidWalls()
    var coarse = FluidCoarse()
    var kernel = Kernel(spacing: 0.1)

    /// What the solver uses now, on its way to `config.spacing`.
    private(set) var spacing: Float = 0
    private var solvedConfig = Config()
    private var solvedGravity = Vec2.zero
    private var solvedSubstep: Float = 0
    private var quietTime: Float = 0
    private(set) var calmness: Float = 0
    /// The surroundings when the liquid fell asleep.
    private var stillWalls: UInt64 = 0

    init() {}

    // MARK: Adding and removing

    public func addParticle(at p: Vec2, velocity: Vec2 = .zero, tag t: UInt8 = 0) {
        guard count < config.maxParticles, p.x.isFinite, p.y.isFinite else { return }
        pos.append(p)
        vel.append(velocity.x.isFinite && velocity.y.isFinite ? velocity : .zero)
        tag.append(t)
        lambda.append(0)
        wake()
    }

    /// Fills a box at rest spacing. Returns how many were added.
    ///
    /// Rows are staggered like stacked oranges, the arrangement still water settles into.
    /// Does not look for shapes in the way.
    @discardableResult public func fill(_ box: AABB, velocity: Vec2 = .zero, tag: UInt8 = 0) -> Int {
        let s = Self.sanitized(config).spacing
        let size = box.upper - box.lower
        guard size.x > 0, size.y > 0, size.x.isFinite, size.y.isFinite else { return 0 }
        let step = Vec2(s * Kernel.hexagonalSpacing, s / Kernel.hexagonalSpacing)
        let rows = max(1, Int(min(size.y / step.y + 0.5, 1e6))), columns = max(1, Int(min(size.x / step.x + 0.1, 1e6)))
        // Center the block, half a stagger of play included. The rounding above keeps particles off the box's edge.
        let origin = box.center - 0.5 * Vec2((Float(columns) - 0.5) * step.x, Float(rows - 1) * step.y)
        let before = count
        for r in 0..<rows {
            for c in 0..<columns {
                guard count < config.maxParticles else { return count - before }
                let stagger: Float = r & 1 == 0 ? 0 : 0.5
                addParticle(at: origin + Vec2(Float(c) + stagger, Float(r)) * step, velocity: velocity, tag: tag)
            }
        }
        return count - before
    }

    public func removeAll() {
        pos.removeAll(); vel.removeAll(); tag.removeAll(); lambda.removeAll()
        wake()
    }

    /// Removes particles outside the box, such as those that fell off the world.
    public func removeOutside(_ box: AABB) {
        var kept = 0
        for i in 0..<count where box.contains(pos[i]) {
            pos[kept] = pos[i]; vel[kept] = vel[i]; tag[kept] = tag[i]; lambda[kept] = lambda[i]
            kept += 1
        }
        guard kept < count else { return }
        pos.resize(kept, fill: .zero); vel.resize(kept, fill: .zero)
        tag.resize(kept, fill: 0); lambda.resize(kept, fill: 0)
        wake()
    }

    // MARK: Stirring

    /// Pushes particles away from `center`: by `strength` m/s at the center, fading to nothing at `radius`.
    /// Negative strength pulls.
    public func applyRadialImpulse(at center: Vec2, radius: Float, strength: Float) {
        guard radius > 0, strength.isFinite, strength != 0 else { return }
        var hit = false
        for i in 0..<count {
            let d = pos[i] - center, l = d.length
            guard l < radius else { continue }
            vel[i] += strength * (1 - l / radius) * (l > 1e-6 ? d / l : Vec2(0, 1))
            hit = true
        }
        if hit { wake() }
    }

    /// Carries particles along with a finger moving at `velocity`: fully at the center, not at all at `radius`.
    public func drag(at center: Vec2, radius: Float, velocity: Vec2) {
        guard radius > 0, velocity.x.isFinite, velocity.y.isFinite else { return }
        var hit = false
        for i in 0..<count {
            let q2 = (pos[i] - center).lengthSquared / (radius * radius)
            guard q2 < 1 else { continue }
            vel[i] += (1 - q2) * (velocity - vel[i])
            hit = true
        }
        if hit { wake() }
    }

    func wake() { isAsleep = false; quietTime = 0; calmness = 0 }

    // MARK: Stepping

    private static func sanitized(_ c: Config) -> Config {
        func clamp(_ x: Float, _ lo: Float, _ hi: Float, _ fallback: Float) -> Float { x.isFinite ? max(lo, min(hi, x)) : fallback }
        var c = c
        c.spacing = clamp(c.spacing, 0.005, 100, 0.1)
        c.density = clamp(c.density, 1e-6, 1e6, 1)
        c.viscosity = clamp(c.viscosity, 0, 1, 0)
        c.surfaceTension = clamp(c.surfaceTension, 0, 1, 0)
        return c
    }

    /// Called by `World.step` after the rigid bodies have moved. Does nothing with no particles.
    func step(_ world: World, _ ctx: StepContext) {
        let n = count, dt = ctx.dt
        guard n > 0, dt > 0 else { return }
        let c = Self.sanitized(config)
        if c != solvedConfig || ctx.gravity != solvedGravity { wake(); solvedConfig = c; solvedGravity = ctx.gravity }

        if spacing == 0 { spacing = c.spacing }
        if spacing != c.spacing { spacing = max(spacing / 1.03, min(spacing * 1.03, c.spacing)); wake() }
        kernel = Kernel(spacing: spacing)

        let bounds = findBounds()
        if isAsleep {
            if walls.fingerprint(world, bounds, kernel) == stillWalls { return }
            wake()
        }

        // Top speed decides the number of substeps. Lone drops in free flight (no neighbors last time) do not count.
        var fast2: Float = 0, any2: Float = 0
        neighborCount.resize(n, fill: 1)
        for i in 0..<n {
            let v2 = vel[i].lengthSquared
            any2 = max(any2, v2)
            if neighborCount[i] > 0 { fast2 = max(fast2, v2) }
        }
        let travel = fast2.squareRoot() * dt / spacing
        // Small particles under strong gravity fall through each other sooner.
        let calm = max(Float(Tuning.minSubsteps), dt * 120, dt * (ctx.gravity.length / (0.015 * spacing)).squareRoot())
        let substeps = Int(min(max(calm, min(travel / Tuning.travelPerSubstep, Float(Tuning.maxSubsteps))), 16).rounded(.up))
        let h = dt / Float(substeps)
        // Pressure impulses are force × time, so they scale with the substep.
        if solvedSubstep > 0, solvedSubstep != h {
            let scale = h / solvedSubstep
            for i in 0..<n { lambda[i] *= scale }
        }
        solvedSubstep = h

        reserveScratch(n)
        let reach = max(1.5 * any2.squareRoot() * h + 4 * h * h * ctx.gravity.length, 2 * spacing)
        grid.fit(bounds, cell: kernel.radius)
        walls.gather(world, bounds, kernel, grid, fluidDensity: c.density, maxTravel: reach)
        // One more for calm water: jitter at rest is what the eye catches first.
        let iterations = max(2, Tuning.iterationsPerStep / substeps) + (calmness > 0 ? 1 : 0)
        for k in 0..<substeps {
            sortParticles()
            walls.place(at: Float(k) / Float(substeps), to: Float(k + 1) / Float(substeps), h: h, gravity: ctx.gravity)
            solve(c, h: h, gravity: ctx.gravity, maxTravel: reach, iterations: iterations, threads: ctx.multithreaded)
        }
        walls.pushBodies(world, spacing: spacing, fluidDensity: c.density, dt: dt, gravity: ctx.gravity)

        var top2: Float = 0, sum2: Float = 0
        for i in 0..<n { let v2 = vel[i].lengthSquared; top2 = max(top2, v2); sum2 += v2 }
        // From 0 at 0.15 m/s typical or 1 m/s top speed to 1 at rest.
        calmness = max(0, 1 - max((sum2 / Float(n)).squareRoot() / 0.15, top2.squareRoot()))
        let limit2 = Tuning.sleepSpeed * Tuning.sleepSpeed
        quietTime = sum2 < limit2 * Float(n) && top2 < 36 * limit2 ? quietTime + dt : 0
        if world.allowSleep, quietTime > Tuning.timeToSleep, !walls.touchesMovingBody {
            isAsleep = true
            for i in 0..<n { vel[i] = .zero }
            stillWalls = walls.fingerprint(world, findBounds(), kernel)
        }
    }

    private func findBounds() -> AABB {
        var lower = pos[0], upper = lower
        for i in 1..<max(count, 1) { lower = pointwiseMin(lower, pos[i]); upper = pointwiseMax(upper, pos[i]) }
        return AABB(lower: lower, upper: upper)
    }

    private func reserveScratch(_ n: Int) {
        coarse.resize(n)
        error.resize(n, fill: 0); gradient.resize(n, fill: .zero); invDiagonal.resize(n, fill: 0); delta.resize(n, fill: 0)
        neighborIndex.resize(n * Kernel.maxNeighbors, fill: 0)
        neighborGradient.resize(n * Kernel.maxNeighbors, fill: .zero)
        // Room to read four at a time up to the end.
        pos.reserve(n + 4); pos2.reserve(n + 4)
        pos2.resize(n, fill: .zero); vel2.resize(n, fill: .zero); tag2.resize(n, fill: 0); lambda2.resize(n, fill: 0)
    }

    /// Reorders all per-particle state by grid cell.
    private func sortParticles() {
        let n = count
        grid.sort(pos.ptr, n)
        let to = grid.target.ptr
        for i in 0..<n {
            let t = Int(to[i])
            pos2.ptr[t] = pos.ptr[i]; vel2.ptr[t] = vel.ptr[i]
            tag2.ptr[t] = tag.ptr[i]; lambda2.ptr[t] = lambda.ptr[i]
        }
        swap(&pos, &pos2); swap(&vel, &vel2); swap(&tag, &tag2); swap(&lambda, &lambda2)
    }
}

extension ParticleFluid {
    /// What one step leaves for the next. The rest is scratch that every step fills again.
    func save(_ c: SaveCoder) {
        c.value(&config); c.value(&isAsleep)
        c.numbers(pos, blank: .zero); c.numbers(vel, blank: .zero); c.numbers(tag, blank: 0); c.numbers(lambda, blank: 0)
        // The next step asks which drops flew alone in the last one.
        c.numbers(neighborCount, blank: 0)
        c.value(&walls)
        c.value(&spacing); c.value(&solvedConfig); c.value(&solvedGravity); c.value(&solvedSubstep)
        c.value(&quietTime); c.value(&calmness); c.value(&stillWalls)
        guard c.isReading else { return }
        if vel.count != count || tag.count != count || lambda.count != count { c.fail() }
        kernel = Kernel(spacing: spacing > 0 ? spacing : 0.1)
    }
}
