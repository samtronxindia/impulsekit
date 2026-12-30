/// The numbers that trade speed for stiffness and calm.
enum Tuning {
    static let minSubsteps = 2
    static let maxSubsteps = 3
    /// In spacings.
    static let travelPerSubstep: Float = 0.75
    /// Shared by the substeps, at least 2 each. Calm water takes fewer substeps and so gets more iterations in each,
    /// which is what lets it come to rest.
    static let iterationsPerStep = 8
    /// Jacobi over-corrects when neighbors cure the same error at once. In still water it converges below 0.66
    /// (twice the diagonal over the largest eigenvalue); less leaves room for disorder.
    static let relaxation: Float = 0.5
    /// Sweeps of the coarse solver and its over-relaxation, 1...2.
    static let coarseSweeps = 12
    static let overRelaxation: Float = 1.5
    /// Part of the density error that velocities cure per substep, and the part that a direct shift cures.
    static let errorReduction: Float = 0.05
    static let shiftReduction: Float = 0.2
    /// Fastest allowed cure of a density error, 1/s, so that crushed water swells and does not explode.
    static let maxErrorRate: Float = 6
    /// Velocity averaging that even the thinnest liquid gets, for calm. Too weak to be seen in waves.
    static let baseViscosity: Float = 0.02
    /// Added as the last ripples die out, so that they do not go on for a minute: more averaging, and drag along walls.
    static let calmViscosity: Float = 0.06
    static let calmFriction: Float = 0.03
    /// The liquid sleeps when its typical (root mean square) speed stays below this and no particle is faster than 6 times that.
    static let sleepSpeed: Float = 0.03
    static let timeToSleep: Float = 0.5
    static let grain = 512
}

/// The smoothing kernel w(r) = k (1 − r/R)², as in Clavet et al. 2005: its slope grows all the way to r = 0,
/// so particles never clump. Scaled so that a particle in still water sums to exactly 1.
struct Kernel {
    /// Kernel radius in spacings. Gives 12 to 18 neighbors. Fewer make the water grainy, more make it slow.
    static let support: Float = 2.25
    /// Slots per particle. The last block of 4 is for padding, see `assemble`.
    static let maxNeighbors = 40
    /// Nearest-neighbor distance over spacing in the densest packing with one particle per spacing².
    static let hexagonalSpacing: Float = 1.0745699

    let spacing: Float
    let radius: Float
    /// k above, which is also what a particle adds to its own density.
    let scale: Float
    /// Relative change of the kernel sum over relative change of the true density: dC / d ln ρ.
    let sensitivity: Float
    /// Walls act from this distance on, with density `wallScale · (1 − d/wallRadius)³`.
    let wallRadius: Float
    let wallScale: Float
    /// Particles are never moved closer to a surface than this.
    let skin: Float

    init(spacing s: Float) {
        spacing = s
        radius = Self.support * s
        // Sum over the densest packing, row by row.
        var sum: Float = 0, sameRow: Float = 0, slopes: Float = 0
        let dx = Self.hexagonalSpacing, dy = 1 / dx
        for row in -3...3 {
            for column in -4...4 {
                let q = Vec2((Float(column) + (row & 1 == 0 ? 0 : 0.5)) * dx, Float(row) * dy).length / Self.support
                guard q < 1 else { continue }
                let w = (1 - q) * (1 - q)
                sum += w; slopes += (1 - q) * q
                if row == 0 { sameRow += w }
            }
        }
        scale = 1 / sum
        sensitivity = slopes / sum
        // Next to a wall the half of the sum beyond it is missing. The wall stands in for exactly that when
        // the first row of particles is half a row away from it.
        wallRadius = 1.5 * s
        let missing = 0.5 * (1 - sameRow / sum), u = 1 - 0.5 * dy / 1.5
        wallScale = missing / (u * u * u)
        skin = 0.15 * s
    }
}

/// Appends the indices in `lo..<hi` that lie within the radius. No branch depends on the outcome: always write,
/// advance only on a hit.
@inline(__always)
private func scan(_ pos: UnsafePointer<Vec2>, _ p: Vec2, _ radius2: Float, _ lo: Int32, _ hi: Int32, _ list: UnsafeMutablePointer<Int32>, _ found: inout Int) {
    var j = lo
    while j < hi {
        // Full lists are rare: only in crushed water. Then the rest is ignored.
        if found >= Kernel.maxNeighbors - 8 { return }
        // Four at a time. Past the end of the run, the mask says no.
        let four = UnsafeRawPointer(pos + Int(j)).loadUnaligned(as: SIMD8<Float>.self)
        let dx = p.x - four.evenHalf, dy = p.y - four.oddHalf
        let near = (dx * dx + dy * dy) .< radius2
        let left = hi &- j
        list[found] = j; found &+= near[0] ? 1 : 0
        list[found] = j &+ 1; found &+= near[1] && left > 1 ? 1 : 0
        list[found] = j &+ 2; found &+= near[2] && left > 2 ? 1 : 0
        list[found] = j &+ 3; found &+= near[3] && left > 3 ? 1 : 0
        j &+= 4
    }
}

/// Four points as x and y.
@inline(__always)
private func gather(_ p: UnsafePointer<Vec2>, _ a: Int, _ b: Int, _ c: Int, _ d: Int) -> (x: SIMD4<Float>, y: SIMD4<Float>) {
    let all = SIMD8(lowHalf: SIMD4(lowHalf: p[a], highHalf: p[b]), highHalf: SIMD4(lowHalf: p[c], highHalf: p[d]))
    return (all.evenHalf, all.oddHalf)
}

/// Σ slopes[k] · values[index[k]], two at a time. Lists are padded, so an odd count may read one more.
@inline(__always)
private func weightedSum(_ slopes: UnsafePointer<Vec2>, _ index: UnsafePointer<Int32>, _ count: Int, _ value: (Int) -> Vec2) -> Vec2 {
    var sum = SIMD4<Float>.zero
    var k = 0
    while k < count {
        sum += UnsafeRawPointer(slopes + k).loadUnaligned(as: SIMD4<Float>.self) * SIMD4(lowHalf: value(Int(index[k])), highHalf: value(Int(index[k + 1])))
        k += 2
    }
    return sum.lowHalf + sum.highHalf
}

extension ParticleFluid {
    /// Everything that changes velocities in one substep, then the move.
    func solve(_ c: Config, h: Float, gravity: Vec2, maxTravel: Float, iterations: Int, threads: Bool) {
        let n = count
        walls.sample(pos.ptr, n, kernel, grid, threads: threads)
        walls.beginImpulses(particleMass: c.density * spacing * spacing)
        let share = viscousShare(c.viscosity, h), isThick = share > 0.8
        assemble(c, h: h, gravity: gravity, share: isThick ? 0 : share, warmStart: !isThick, threads: threads)
        swap(&vel, &vel2)
        if isThick {
            // Viscosity first, then pressure. The other way around it would wipe out what pressure had just put right,
            // and pressure would build up without end.
            thicken(share: share, threads: threads)
            delta.ptr.update(from: lambda.ptr, count: n)
            applyPressure(threads: threads)
        }
        walls.applyPressure(lambda.ptr)
        // Long waves first, on the coarse grid, then the short ones between neighbors.
        coarse.assemble(pos.ptr, grid, threads: threads)
        findExcess(h: h, threads: threads)
        coarse.solve(pos.ptr, excess: delta.ptr, n, grid, threads: threads)
        addCoarsePressure(threads: threads)
        applyPressure(threads: threads)
        walls.applyPressure(delta.ptr)
        for _ in 0..<iterations {
            updatePressure(h: h, threads: threads)
            applyPressure(threads: threads)
            walls.applyPressure(delta.ptr)
        }
        walls.applyFriction(vel.ptr, amount: min(0.8, 0.002 + share - viscousShare(0, h) + calmness * Tuning.calmFriction))
        findShifts(threads: threads)
        walls.advect(pos.ptr, vel.ptr, vel2.ptr, n, h: h, kernel, grid, maxTravel: maxTravel, threads: threads)
    }

    /// Share of the velocity difference to its neighbors that a particle should lose in one substep. More than 1 means that
    /// momentum has to travel farther than to the next neighbor. Kinematic viscosity ν spreads momentum over √(4νh) in
    /// time h, so the share is 4νh / spacing². Honey is ν = 0.6 m²/s here: more than real, but it looks right on a screen.
    private func viscousShare(_ viscosity: Float, _ h: Float) -> Float {
        Tuning.baseViscosity + calmness * Tuning.calmViscosity + 4 * 0.6 * viscosity * viscosity * viscosity * h / (spacing * spacing)
    }

    /// Thick liquid: spreads `share` over several passes of plain averaging. Equal passes would have to stay below a share of 1
    /// each. "Super time stepping" (Alexiades et al. 1996) makes some far bigger and lets the others, chosen from the
    /// roots of a Chebyshev polynomial, repair the damage: n passes then do the work of about n²/2.
    private func thicken(share: Float, threads: Bool) {
        let damping: Float = 0.02
        func sizes(_ n: Int, _ body: (Float) -> Void) {
            for j in 1...n { body(1 / ((damping - 1) * _cos(Float(2 * j - 1) * .pi / Float(2 * n)) + 1 + damping)) }
        }
        var passes = 0, reach: Float = 0
        while reach < share && passes < 8 {
            passes += 1; reach = 0
            sizes(passes) { reach += $0 }
        }
        let n = count, base = kernel.radius * kernel.radius / (4 * kernel.scale * (1 - kernel.scale))
        sizes(passes) { size in
            let factor = size * min(1, share / reach) * base
            let vel = vel.ptr, out = vel2.ptr, neighborCount = neighborCount.ptr, index = neighborIndex.ptr, slopes = neighborGradient.ptr
            parallelFor(n, grain: Tuning.grain, enabled: threads) { range in
                for i in range {
                    let v = vel[i], first = i * Kernel.maxNeighbors
                    var sum = Vec2.zero
                    // The weight w follows from the slope of the kernel: w = slope² R² / 4k.
                    for k in first..<(first + Int(neighborCount[i])) { sum += slopes[k].lengthSquared * (vel[Int(index[k])] - v) }
                    out[i] = v + factor * sum
                }
            }
            swap(&self.vel, &vel2)
        }
    }

    /// One pass that does all the kernel work: finds neighbors, sums densities, and adds gravity, thin viscosity,
    /// surface tension and the warm start (last pressures) to the velocities, written to `vel2`.
    private func assemble(_ c: Config, h: Float, gravity: Vec2, share: Float, warmStart: Bool, threads: Bool) {
        let n = count, grid = grid, tiny = 1e-6 * spacing
        let pos = pos.ptr, vel = vel.ptr, lambda = lambda.ptr, out = vel2.ptr
        let error = error.ptr, gradient = gradient.ptr, invDiagonal = invDiagonal.ptr, neighborCount = neighborCount.ptr
        let index = neighborIndex.ptr, slopes = neighborGradient.ptr
        let lean = coarse.lean.ptr, reach = coarse.reach.ptr, shares = coarse.bodyShare.ptr
        let start = grid.cellStart.ptr
        let contactCount = walls.contactCount.ptr, contacts = walls.contacts.ptr, movers = walls.movers.ptr

        let radius2 = kernel.radius * kernel.radius, invRadius = 1 / kernel.radius
        let scale = kernel.scale, slopeScale = -2 * scale * invRadius
        // Monaghan-style velocity averaging (XSPH) between symmetric pairs, so momentum is conserved.
        let viscosity = share / (1 - scale), warm: Float = warmStart ? 1 : 0
        // Attraction between particles more than half a kernel apart. Inside the liquid it cancels; at the
        // surface it pulls inward (after Akinci et al. 2013).
        let cohesion = c.surfaceTension * h * 3.2 / spacing

        parallelFor(n, grain: Tuning.grain, enabled: threads) { range in
            let zero = SIMD4<Float>.zero, far = SIMD4<Float>(repeating: .infinity), lanes = SIMD4<Float>(0, 1, 2, 3)
            var runStart: (Int32, Int32, Int32, Int32, Int32, Int32) = (0, 0, 0, 0, 0, 0)
            var runEnd = runStart, lastCell = SIMD2<Int32>(repeating: .min), wraps = false
            for i in range {
                let p = pos[i], cell = grid.cell(p)
                if cell != lastCell {
                    // Three rows of three cells. Each row is one run of memory, or two where the table wraps.
                    lastCell = cell
                    wraps = false
                    withUnsafeMutableBytes(of: &runStart) { a in withUnsafeMutableBytes(of: &runEnd) { b in
                        let a = a.bindMemory(to: Int32.self), b = b.bindMemory(to: Int32.self)
                        for r in 0..<3 {
                            let y = cell.y &- 1 &+ Int32(r)
                            let left = Int(grid.slot(cell.x &- 1, y)), middle = Int(grid.slot(cell.x, y)), right = Int(grid.slot(cell.x &+ 1, y))
                            if left <= right {
                                a[r] = start[left]; b[r] = start[right + 1]
                                a[r + 3] = 0; b[r + 3] = 0
                            } else {
                                wraps = true
                                a[r] = start[left]; b[r] = start[(middle > left ? middle : left) + 1]
                                a[r + 3] = start[middle < right ? middle : right]; b[r + 3] = start[right + 1]
                            }
                        }
                    } }
                }

                // Candidates in reach, i itself left out of the middle row.
                let mine = index + i * Kernel.maxNeighbors
                var found = 0
                let me = Int32(truncatingIfNeeded: i)
                scan(pos, p, radius2, runStart.0, runEnd.0, mine, &found)
                if runStart.1 <= me && me < runEnd.1 {
                    scan(pos, p, radius2, runStart.1, me, mine, &found)
                    scan(pos, p, radius2, me &+ 1, runEnd.1, mine, &found)
                } else {
                    scan(pos, p, radius2, runStart.1, runEnd.1, mine, &found)
                }
                scan(pos, p, radius2, runStart.2, runEnd.2, mine, &found)
                if wraps {
                    scan(pos, p, radius2, runStart.3, runEnd.3, mine, &found)
                    if runStart.4 <= me && me < runEnd.4 {
                        scan(pos, p, radius2, runStart.4, me, mine, &found)
                        scan(pos, p, radius2, me &+ 1, runEnd.4, mine, &found)
                    } else {
                        scan(pos, p, radius2, runStart.4, runEnd.4, mine, &found)
                    }
                    scan(pos, p, radius2, runStart.5, runEnd.5, mine, &found)
                }
                neighborCount[i] = Int32(truncatingIfNeeded: found)

                // Kernel sums, four neighbors at a time. The last block is filled up with i itself, which
                // has no effect once its weight is masked out.
                mine[found] = me; mine[found + 1] = me; mine[found + 2] = me
                let v = vel[i], l = lambda[i]
                var density = zero, gx = zero, gy = zero, squares = zero, dvx = zero, dvy = zero, lever = zero, nearest = far
                let slopesOut = UnsafeMutableRawPointer(slopes + i * Kernel.maxNeighbors)
                var k = 0
                while k < found {
                    let a = Int(mine[k]), b = Int(mine[k + 1]), c = Int(mine[k + 2]), d = Int(mine[k + 3])
                    let filler = lanes .>= SIMD4(repeating: Float(found - k))
                    let (x, y) = gather(pos, a, b, c, d), (vx, vy) = gather(vel, a, b, c, d)
                    let dx = p.x - x, dy = p.y - y
                    let r = (dx * dx + dy * dy).squareRoot()
                    let close = r.replacing(with: far, where: filler)
                    nearest = nearest.replacing(with: close, where: close .< nearest)
                    // Rounding can make u slightly negative at the rim. That is harmless.
                    let u = (1 - r * invRadius).replacing(with: zero, where: filler)
                    let w = scale * u * u, slope = slopeScale * u, inv = 1 / (r + tiny)
                    density += w
                    squares += slope * slope
                    lever += slope * r
                    // ∇w = slope · d / r.
                    let s = slope * inv, sx = s * dx, sy = s * dy
                    gx += sx; gy += sy
                    // Velocity change: viscosity, cohesion and warm start.
                    let drag = viscosity * w
                    let attraction = u * (1 - 2 * u)
                    let pull = attraction.replacing(with: zero, where: attraction .< zero) * inv * cohesion
                    let push = (l + SIMD4(lambda[a], lambda[b], lambda[c], lambda[d])) * warm * s + pull
                    dvx += drag * (vx - v.x) - push * dx
                    dvy += drag * (vy - v.y) - push * dy
                    // x and y interleaved, as four Vec2.
                    slopesOut.storeBytes(of: SIMD4(sx[0], sy[0], sx[1], sy[1]), toByteOffset: 8 * k, as: SIMD4<Float>.self)
                    slopesOut.storeBytes(of: SIMD4(sx[2], sy[2], sx[3], sy[3]), toByteOffset: 8 * k + 16, as: SIMD4<Float>.self)
                    k += 4
                }

                var sum = scale + density.sum(), g = Vec2(gx.sum(), gy.sum()), dv = Vec2(dvx.sum(), dvy.sum()) + h * gravity
                var bodyShare: Float = 0
                for s in 0..<Int(contactCount[i]) {
                    let c = contacts[i * FluidWalls.maxContacts + s]
                    sum += c.density
                    g += c.gradient
                    dv -= warm * l * c.gradient
                    if c.mover >= 0 { bodyShare += movers[Int(c.mover)].response(to: c) }
                }
                error[i] = sum - 1
                gradient[i] = g
                lean[i] = g + Vec2(gx.sum(), gy.sum())
                reach[i] = -0.5 * lever.sum()
                shares[i] = bodyShare
                // Effective inverse mass of the constraint: ∇C · M⁻¹ · ∇Cᵀ over all it moves.
                let own = g.lengthSquared + squares.sum()
                let total = own / Tuning.relaxation + bodyShare
                invDiagonal[i] = total > 0 ? 1 / (total + 1e-3 * invRadius * invRadius) : 0
                if nearest.min() <= 2 * tiny { dv += separate(i, pos, neighborCount) * (0.1 * spacing / h / Float(Kernel.maxNeighbors)) }
                out[i] = v + dv
            }
        }
    }

    /// Particles in exactly the same place have no direction to part in. Any will do if both agree on it.
    @inline(never)
    private func separate(_ i: Int, _ pos: UnsafePointer<Vec2>, _ neighborCount: UnsafePointer<Int32>) -> Vec2 {
        var sum = Vec2.zero
        for k in 0..<Int(neighborCount[i]) {
            let j = Int(neighborIndex.ptr[i * Kernel.maxNeighbors + k])
            guard (pos[j] - pos[i]).length <= 2e-6 * spacing else { continue }
            let q = Rot(Float(min(i, j) & 1023) * 2.4)
            sum += (i < j ? 1 : -1) * Vec2(q.c, q.s)
        }
        return sum
    }

    /// How fast constraint i is being violated, beyond what is allowed: dC/dt + bias, where the bias makes room
    /// for (or asks back) part of the present error.
    @inline(__always)
    private func excess(_ i: Int, _ s: SolverPointers) -> Float {
        let base = i * Kernel.maxNeighbors
        let others = weightedSum(s.slopes + base, s.index + base, Int(s.neighborCount[i])) { s.vel[$0] }
        var rate = s.gradient[i].dot(s.vel[i]) - (others.x + others.y)
        for k in 0..<Int(s.contactCount[i]) {
            let c = s.contacts[i * FluidWalls.maxContacts + k]
            if c.mover >= 0 { rate -= c.gradient.dot(s.movers[Int(c.mover)].velocity(at: c.arm)) }
        }
        // A particle without pressure may use up its room within the substep. One under pressure is cured
        // slowly, in both directions: a stiff cure and pressures that build up over time would swing.
        let e = s.error[i], invH = s.invH
        let share = e < 0 && s.lambda[i] == 0 ? 1 : Tuning.errorReduction
        return rate + min(e * share * invH, Tuning.maxErrorRate)
    }

    /// The solver's arrays, looked up once per pass.
    private struct SolverPointers {
        let vel: UnsafeMutablePointer<Vec2>, lambda: UnsafeMutablePointer<Float>
        let error: UnsafeMutablePointer<Float>, gradient: UnsafeMutablePointer<Vec2>, neighborCount: UnsafeMutablePointer<Int32>
        let index: UnsafeMutablePointer<Int32>, slopes: UnsafeMutablePointer<Vec2>
        let contactCount: UnsafeMutablePointer<UInt8>, contacts: UnsafeMutablePointer<FluidWalls.Contact>, movers: UnsafeMutablePointer<FluidWalls.Mover>
        let invH: Float
        init(_ f: ParticleFluid, h: Float) {
            vel = f.vel.ptr; lambda = f.lambda.ptr; error = f.error.ptr; gradient = f.gradient.ptr
            neighborCount = f.neighborCount.ptr; index = f.neighborIndex.ptr; slopes = f.neighborGradient.ptr
            contactCount = f.walls.contactCount.ptr; contacts = f.walls.contacts.ptr; movers = f.walls.movers.ptr
            invH = 1 / h
        }
    }

    /// The right side for the coarse solver, into `delta`: zero where there is no pressure and no need for any.
    private func findExcess(h: Float, threads: Bool) {
        let s = SolverPointers(self, h: h), delta = delta.ptr
        parallelFor(count, grain: Tuning.grain, enabled: threads) { range in
            for i in range {
                let e = excess(i, s)
                delta[i] = s.lambda[i] > 0 || e > 0 ? e : 0
            }
        }
    }

    /// Takes over the coarse solution where there was something to solve. Turns `delta` from excess into change of λ.
    private func addCoarsePressure(threads: Bool) {
        let lambda = lambda.ptr, delta = delta.ptr, pos = pos.ptr
        parallelFor(count, grain: Tuning.grain, enabled: threads) { range in
            for i in range where delta[i] != 0 {
                let new = max(0, lambda[i] + coarse.value(at: pos[i]))
                delta[i] = new - lambda[i]
                lambda[i] = new
            }
        }
    }

    /// First half of a Jacobi iteration: correct each λ in proportion to its excess. λ stays ≥ 0, water does not pull.
    private func updatePressure(h: Float, threads: Bool) {
        let s = SolverPointers(self, h: h), delta = delta.ptr, invDiagonal = invDiagonal.ptr
        parallelFor(count, grain: Tuning.grain, enabled: threads) { range in
            for i in range {
                let old = s.lambda[i]
                let new = max(0, old + excess(i, s) * invDiagonal[i])
                s.lambda[i] = new
                delta[i] = new - old
            }
        }
    }

    /// Second half: push each particle by its own and its neighbors' corrections. Pairs get equal and
    /// opposite pushes because ∇w(ij) = −∇w(ji).
    private func applyPressure(threads: Bool) {
        let vel = vel.ptr, delta = delta.ptr, neighborCount = neighborCount.ptr, gradient = gradient.ptr
        let index = neighborIndex.ptr, slopes = neighborGradient.ptr
        parallelFor(count, grain: Tuning.grain, enabled: threads) { range in
            for i in range {
                // Σ (δi + δj) ∇w(ij), with Σ ∇w(ij) and the walls' part already in `gradient`.
                let base = i * Kernel.maxNeighbors
                let push = delta[i] * gradient[i]
                    + weightedSum(slopes + base, index + base, Int(neighborCount[i])) { Vec2(repeating: delta[$0]) }
                vel[i] -= push
            }
        }
    }

    /// Position correction, the original PBF step: moves particles apart where density is too high, without
    /// touching their velocities. If it did, every cured error would leave some speed behind and the water would boil.
    private func findShifts(threads: Bool) {
        let delta = delta.ptr, error = error.ptr, invDiagonal = invDiagonal.ptr, out = vel2.ptr
        let neighborCount = neighborCount.ptr, gradient = gradient.ptr, index = neighborIndex.ptr, slopes = neighborGradient.ptr
        parallelFor(count, grain: Tuning.grain, enabled: threads) { range in
            for i in range { delta[i] = max(0, min(error[i], 0.5)) * Tuning.shiftReduction * invDiagonal[i] }
        }
        parallelFor(count, grain: Tuning.grain, enabled: threads) { range in
            for i in range {
                let base = i * Kernel.maxNeighbors
                let shift = delta[i] * gradient[i]
                    + weightedSum(slopes + base, index + base, Int(neighborCount[i])) { Vec2(repeating: delta[$0]) }
                out[i] = -shift
            }
        }
    }
}
