/// How the liquid feels shapes, and shapes the liquid.
///
/// A particle near a wall lacks neighbors on that side, so its density would be too low and it would sink into the
/// wall. Instead the wall counts as a half-space full of still water: a density that depends on the distance to
/// the surface (the idea of "density maps", Koschier & Bender 2017). Its pressure then holds the particle off the wall,
/// and the opposite impulse goes to the body. Nothing else is needed for buoyancy: pressure grows with depth,
/// so a body is pushed harder from below than from above, and Archimedes' law emerges.
struct FluidWalls {
    static let maxContacts = 4

    /// A particle near a surface.
    struct Contact {
        /// Density the wall stands for, and its derivative with respect to the particle's position.
        var density: Float
        var gradient: Vec2
        /// From the body's center of mass to the particle.
        var arm: Vec2
        /// Index into `movers`, or −1 for a wall at rest.
        var mover: Int32
        var obstacle: Int32
    }

    /// A body in reach of the liquid. `velocity` includes the impulses received so far.
    struct Mover {
        var body: Int32
        var from: Transform, to: Transform
        var center: Vec2 = .zero, center0: Vec2, center1: Vec2
        var linear: Vec2, angular: Float
        /// Zero unless dynamic and awake.
        var invMass: Float, invInertia: Float
        var gravityScale: Float
        var area: Float = 0
        /// The body's true mass over the mass it has in the liquid's solver, see `weighDown`.
        var ratio: Float = 1
        /// Sums over all contacts, see `response`.
        var sumLinear: Float = 0, sumAngular: Float = 0
        var impulse: Vec2 = .zero, angularImpulse: Float = 0
        var particleMass: Float = 0

        @inline(__always) func velocity(at arm: Vec2) -> Vec2 { linear + cross(angular, arm) }

        /// How much the body gives way under a contact, if all its contacts pushed alike. Counting only this one
        /// would overshoot, since hundreds push at once (as in "mass splitting", Tonge et al. 2012).
        @inline(__always) func response(to c: Contact) -> Float {
            particleMass * (invMass * c.gradient.length * sumLinear + invInertia * abs(c.arm.cross(c.gradient)) * sumAngular)
        }
        @inline(__always) mutating func push(_ p: Vec2, at arm: Vec2) {
            impulse += p; angularImpulse += arm.cross(p)
            linear += invMass * p; angular += invInertia * arm.cross(p)
        }
    }

    /// A shape in reach of the liquid.
    struct Obstacle {
        var geometry: ConvexShape
        var mover: Int32
        /// 0 dynamic, 1 kinematic, 2 fixed.
        var rank: Int32
        /// Placement at the start and end of the substep.
        var from: Transform, to: Transform
    }

    /// What the last step taught about a body.
    struct Memory {
        var generation: UInt32 = .max
        /// The liquid's push, smoothed over time.
        var force: Vec2 = .zero
        /// `force` when the body was last awake. When the two differ much, a sleeping body wakes.
        var asleepForce: Vec2 = .zero
        /// Velocity after the last step, and what it would be now had only gravity and the liquid acted.
        var linear: Vec2 = .zero, expected: Vec2 = .zero
        /// Differences up to this mean nothing.
        var tolerance: Float = 1e-3
        /// From 0, dry, to 1, at least half under water.
        var wetness: Float = 0
        /// The step in which the body was last near the liquid.
        var step: UInt32 = 0
    }
    private var stepCount: UInt32 = 0

    let obstacles = Buffer<Obstacle>(), movers = Buffer<Mover>()
    let contacts = Buffer<Contact>(), contactCount = Buffer<UInt8>()
    /// Particles with at least one contact, ascending.
    private let touching = Buffer<Int32>()
    private let kicks = Buffer<Kick>()
    private let moverOfBody = Buffer<Int32>()
    private let memory = Buffer<Memory>()
    /// Obstacles per grid cell, as start indices into one list.
    private let cellStart = Buffer<Int32>(), cellItems = Buffer<Int32>()
    private let pairs = Buffer<(cell: Int32, obstacle: Int32)>()
    private let found = Buffer<Int32>()
    private(set) var touchesMovingBody = false

    /// A particle's impact on a body, found while moving. Applied afterwards, one by one.
    private struct Kick { var mover: Int32 = -1; var arm: Vec2 = .zero; var impulse: Vec2 = .zero }

    // MARK: Finding shapes

    /// Collects the shapes in reach once per step and lists them per grid cell.
    mutating func gather(_ world: World, _ bounds: AABB, _ kernel: Kernel, _ grid: FluidGrid, fluidDensity: Float, maxTravel: Float) {
        obstacles.removeAll(); movers.removeAll(); pairs.removeAll()
        stepCount &+= 1
        let reach = kernel.wallRadius + maxTravel
        find(world, bounds.expanded(by: reach + kernel.radius))
        moverOfBody.resize(world.bodies.count, fill: -1)
        memory.resize(world.bodies.count, fill: Memory())
        for rank in Int32(0)...2 {
            for f in 0..<found.count {
                let shape = world.shapes[found[f]], body = world.bodies[shape.body]
                guard (body.type == .dynamic ? 0 : body.type == .kinematic ? 1 : 2) == rank else { continue }
                var mover: Int32 = -1
                if body.type != .fixed {
                    mover = moverOfBody[shape.body]
                    if mover < 0 { mover = addMover(shape.body, body) }
                }
                if mover >= 0 { movers[mover].area += shape.geometry.massData(density: 1).mass }
                let m = mover >= 0 ? movers[mover] : nil
                let o = Obstacle(geometry: shape.geometry, mover: mover, rank: rank,
                                 from: m?.from ?? body.transform, to: m?.to ?? body.transform)
                listCells(Int32(obstacles.count), o, bounds, reach, grid)
                obstacles.append(o)
            }
        }
        for i in 0..<movers.count {
            moverOfBody[movers[i].body] = -1
            if movers[i].invMass > 0 { weighDown(&movers[i], world.bodies[movers[i].body], fluidDensity) }
        }

        // Counting sort of the pairs by cell; obstacles stay in order within a cell.
        let cells = grid.cellCount
        cellStart.resize(cells + 1, fill: 0); cellItems.resize(pairs.count, fill: 0)
        let start = cellStart.ptr
        start.update(repeating: 0, count: cells + 1)
        for p in 0..<pairs.count { start[Int(pairs[p].cell)] += 1 }
        var sum: Int32 = 0
        for c in 0...cells { sum += start[c]; start[c] = sum }
        for p in stride(from: pairs.count - 1, through: 0, by: -1) {
            let c = Int(pairs[p].cell)
            start[c] -= 1
            cellItems[start[c]] = pairs[p].obstacle
        }
    }

    /// Solid shapes whose boxes touch `box`, by ascending index.
    private func find(_ world: World, _ box: AABB) {
        found.removeAll()
        world.broadPhase.query(box) { s in
            if !world.shapes[s].isSensor { found.append(s) }
            return true
        }
        // The tree's order depends on its history. Ours must not.
        var list = UnsafeMutableBufferPointer(start: found.ptr, count: found.count)
        list.sort()
    }

    private func addMover(_ index: Int32, _ body: Body) -> Int32 {
        let moves = body.isAwake, frees = moves && body.type == .dynamic
        // Bodies have already moved in this step; replay that motion over the substeps.
        let q0 = moves ? body.q0 : body.q, c0 = moves ? body.center0 : body.center
        let m = Mover(body: index,
                      from: Transform(p: c0 - q0.rotate(body.localCenter), q: q0), to: body.transform,
                      center0: c0, center1: body.center,
                      linear: moves ? body.linearVelocity : .zero, angular: moves ? body.angularVelocity : 0,
                      invMass: frees ? body.invMass : 0, invInertia: frees ? body.invInertia : 0,
                      gravityScale: frees ? body.gravityScale : 0)
        movers.append(m)
        moverOfBody[index] = Int32(movers.count - 1)
        return Int32(movers.count - 1)
    }

    /// Makes a body heavier than it is, in the eyes of the liquid, for two reasons.
    ///
    /// Something else may hold it: a floor, a neighbor, a joint. The liquid does not know about those, but it does know that its last
    /// push did not have the full effect. Otherwise water that presses a box against a wall would believe
    /// that the box gives way, and squeeze into it.
    ///
    /// And a body much lighter than the water it displaces would jump at the slightest imbalance of pressure. In reality it cannot,
    /// for it has to carry water along ("added mass"). The solver finds that out by itself, but in more iterations than we have.
    private func weighDown(_ m: inout Mover, _ body: Body, _ fluidDensity: Float) {
        let note = memory[m.body]
        guard note.generation == body.generation && note.step == stepCount &- 1 else { return }
        let held = (body.linearVelocity - note.expected).length, moved = (body.linearVelocity - note.linear).length
        let freedom = 1 - held / (held + moved + note.tolerance)
        m.ratio = min(1, body.mass / max(0.2 * fluidDensity * m.area * note.wetness, 1e-12))
        let share = freedom * m.ratio
        m.invMass *= share; m.invInertia *= share; m.gravityScale *= share
    }

    /// Notes every cell from which a particle could reach the obstacle within this step.
    private func listCells(_ index: Int32, _ o: Obstacle, _ bounds: AABB, _ reach: Float, _ grid: FluidGrid) {
        // The farthest any point of the shape moved.
        var motion: Float = 0
        for i in 0..<Int(o.geometry.count) { motion = max(motion, (o.to.apply(o.geometry.point(i)) - o.from.apply(o.geometry.point(i))).length) }
        let box = o.geometry.aabb(o.from).union(o.geometry.aabb(o.to)).expanded(by: reach)
        let area = bounds.expanded(by: reach)
        guard box.overlaps(area) else { return }
        let lo = grid.cell(pointwiseMax(box.lower, area.lower)), hi = grid.cell(pointwiseMin(box.upper, area.upper))
        guard hi.x - lo.x <= grid.maskX, hi.y - lo.y <= grid.maskY else {
            // Wider than the table, which then wraps: list it everywhere.
            for c in 0..<grid.cellCount { pairs.append((Int32(c), index)) }
            return
        }
        let size = 1 / grid.invCell, limit = reach + motion + 0.7072 * size
        for y in lo.y...hi.y {
            for x in lo.x...hi.x {
                let center = (Vec2(Float(x), Float(y)) + 0.5) * size
                if o.geometry.signedDistance(o.to.unapply(center)).distance < limit { pairs.append((grid.slot(x, y), index)) }
            }
        }
    }

    /// Places moving obstacles for the substep that covers `a...b` of the step, and lets gravity act on their bodies.
    func place(at a: Float, to b: Float, h: Float, gravity: Vec2) {
        guard movers.count > 0 else { return }
        for i in 0..<movers.count {
            movers[i].center = movers[i].center0 + a * (movers[i].center1 - movers[i].center0)
            movers[i].linear += (h * movers[i].gravityScale) * gravity
        }
        for i in 0..<obstacles.count where obstacles[i].mover >= 0 {
            let m = movers[obstacles[i].mover]
            obstacles[i].from = Self.blend(m, a)
            obstacles[i].to = Self.blend(m, b)
        }
    }
    private static func blend(_ m: Mover, _ t: Float) -> Transform {
        if t >= 1 { return m.to }
        let c = m.from.q.c + t * (m.to.q.c - m.from.q.c), s = m.from.q.s + t * (m.to.q.s - m.from.q.s)
        let l = (c * c + s * s).squareRoot()
        guard l > 0.1 else { return m.to }
        // Blend centers, not origins, or a spinning body would shrink toward its axis.
        let q = Rot(c: c / l, s: s / l), center = m.center0 + t * (m.center1 - m.center0)
        let local = m.to.q.unrotate(m.center1 - m.to.p)
        return Transform(p: center - q.rotate(local), q: q)
    }

    // MARK: Pressure

    /// Finds the surfaces near each particle, nearest first.
    func sample(_ pos: UnsafePointer<Vec2>, _ n: Int, _ kernel: Kernel, _ grid: FluidGrid, threads: Bool) {
        contactCount.resize(n, fill: 0)
        contacts.resize(n * Self.maxContacts, fill: Contact(density: 0, gradient: .zero, arm: .zero, mover: -1, obstacle: -1))
        touching.removeAll()
        let counts = contactCount.ptr
        guard obstacles.count > 0 else { counts.update(repeating: 0, count: n); return }
        let contacts = contacts.ptr, obstacles = obstacles.ptr, movers = movers.ptr
        let start = cellStart.ptr, items = cellItems.ptr
        let radius = kernel.wallRadius, scale = kernel.wallScale
        parallelFor(n, grain: Tuning.grain, enabled: threads) { range in
            for i in range {
                counts[i] = 0
                let cell = grid.cell(pos[i]), slot = Int(grid.slot(cell.x, cell.y))
                guard start[slot] < start[slot + 1] else { continue }
                // While searching, `density` holds the distance and `gradient` the normal.
                let mine = contacts + i * Self.maxContacts
                var count = 0
                for s in start[slot]..<start[slot + 1] {
                    let index = items[Int(s)], o = obstacles + Int(index)
                    let hit = o.pointee.geometry.signedDistance(o.pointee.from.unapply(pos[i]))
                    guard hit.distance < radius else { continue }
                    var k = count
                    if count == Self.maxContacts {
                        if hit.distance >= mine[count - 1].density { continue }
                        k = count - 1
                    } else { count += 1 }
                    while k > 0 && mine[k - 1].density > hit.distance { mine[k] = mine[k - 1]; k -= 1 }
                    let mover = o.pointee.mover
                    mine[k] = Contact(density: hit.distance, gradient: o.pointee.from.q.rotate(hit.normal),
                                      arm: mover >= 0 ? pos[i] - movers[Int(mover)].center : .zero, mover: mover, obstacle: index)
                }
                for k in 0..<count where mine[k].density < 0 && mine[k].mover >= 0 {
                    Self.findWayOut(mine, k, count, obstacles, pos[i], radius)
                }
                var kept = 0
                for k in 0..<count {
                    var c = mine[k]
                    // Surfaces that face the same way hide each other: a floor of many segments is one wall.
                    var visible: Float = 1
                    for m in 0..<kept { visible = min(visible, 1 + mine[m].gradient.normalized.dot(c.gradient)) }
                    guard visible > 0.01 else { continue }
                    // Inside the shape the density keeps growing, linearly.
                    let u = 1 - max(c.density, 0) / radius, slope = -3 * scale * u * u / radius
                    c.density = visible * (scale * u * u * u + slope * min(c.density, 0))
                    c.gradient *= visible * slope
                    mine[kept] = c
                    kept += 1
                }
                counts[i] = UInt8(kept)
            }
        }
        for i in 0..<n where counts[i] > 0 { touching.append(Int32(i)) }
    }

    /// A particle that a body has run over, with a wall behind it, cannot leave through the nearest face. Points contact `k`
    /// at the nearest face that is open instead, or water would pile up in the closing gap.
    private static func findWayOut(_ contacts: UnsafeMutablePointer<Contact>, _ k: Int, _ count: Int, _ obstacles: UnsafePointer<Obstacle>, _ p: Vec2, _ radius: Float) {
        func isOpen(_ n: Vec2) -> Bool {
            for m in 0..<count where contacts[m].mover != contacts[k].mover && contacts[m].gradient.dot(n) < -0.3 { return false }
            return true
        }
        if isOpen(contacts[k].gradient) { return }
        let o = obstacles + Int(contacts[k].obstacle), local = o.pointee.from.unapply(p)
        var best = Float.infinity
        for f in 0..<Int(o.pointee.geometry.count) {
            let normal = o.pointee.from.q.rotate(o.pointee.geometry.normal(f))
            let depth = o.pointee.geometry.normal(f).dot(o.pointee.geometry.point(f) - local) + o.pointee.geometry.radius
            if depth < best && isOpen(normal) { best = depth; contacts[k].gradient = normal }
        }
    }

    /// Sums over contacts for `Mover.response`.
    func beginImpulses(particleMass: Float) {
        for m in 0..<movers.count { movers[m].sumLinear = 0; movers[m].sumAngular = 0; movers[m].particleMass = particleMass }
        forEachBodyContact { _, c, m in
            m.pointee.sumLinear += c.gradient.length
            m.pointee.sumAngular += abs(c.arm.cross(c.gradient))
        }
    }

    @inline(__always)
    private func forEachBodyContact(_ body: (Int, Contact, UnsafeMutablePointer<Mover>) -> Void) {
        guard movers.count > 0 else { return }
        for t in 0..<touching.count {
            let i = Int(touching[t])
            for s in 0..<Int(contactCount[i]) {
                let c = contacts[i * Self.maxContacts + s]
                if c.mover >= 0 { body(i, c, movers.ptr + Int(c.mover)) }
            }
        }
    }

    /// The bodies' side of the pressure impulses `amount` (λ or its change), which the particles have had already.
    func applyPressure(_ amount: UnsafePointer<Float>) {
        forEachBodyContact { i, c, m in
            if amount[i] != 0 { m.pointee.push(m.pointee.particleMass * amount[i] * c.gradient, at: c.arm) }
        }
    }

    /// Slows sliding along surfaces by the share `amount`.
    func applyFriction(_ vel: UnsafeMutablePointer<Vec2>, amount: Float) {
        for t in 0..<touching.count {
            let i = Int(touching[t])
            for s in 0..<Int(contactCount[i]) {
                let c = contacts[i * Self.maxContacts + s]
                let tangent = c.gradient.normalized.leftPerp
                if c.mover < 0 {
                    vel[i] -= amount * tangent.dot(vel[i]) * tangent
                } else {
                    let m = movers.ptr + Int(c.mover), mass = m.pointee.particleMass
                    let slip = tangent.dot(vel[i] - m.pointee.velocity(at: c.arm)), lever = c.arm.cross(tangent)
                    let dv = amount * slip / (1 + mass * (m.pointee.invMass + lever * lever * m.pointee.invInertia))
                    vel[i] -= dv * tangent
                    m.pointee.push(mass * dv * tangent, at: c.arm)
                }
            }
        }
    }

    // MARK: Moving

    /// Moves the particles, keeping them outside of all shapes.
    func advect(_ pos: UnsafeMutablePointer<Vec2>, _ vel: UnsafeMutablePointer<Vec2>, _ shift: UnsafePointer<Vec2>, _ n: Int, h: Float,
                _ kernel: Kernel, _ grid: FluidGrid, maxTravel: Float, threads: Bool) {
        kicks.resize(movers.count > 0 ? n : 0, fill: Kick())
        let kicks = kicks.ptr, hasMovers = movers.count > 0
        let start = cellStart.ptr, items = cellItems.ptr, obstacles = obstacles.ptr, movers = movers.ptr
        let contacts = contacts.ptr, contactCount = contactCount.ptr
        let maxSpeed = maxTravel / h, skin = kernel.skin, hasObstacles = self.obstacles.count > 0
        parallelFor(n, grain: Tuning.grain, enabled: threads) { range in
            for i in range {
                if hasMovers { kicks[i].mover = -1 }
                var v = vel[i]
                let speed2 = v.lengthSquared
                if !(speed2 <= maxSpeed * maxSpeed) {
                    v = speed2.isFinite ? v * (maxSpeed / speed2.squareRoot()) : .zero
                    vel[i] = v
                }
                let x0 = pos[i]
                var x1 = x0 + h * v + shift[i]
                defer { pos[i] = x1 }
                guard hasObstacles else { continue }
                let cell = grid.cell(x0), slot = Int(grid.slot(cell.x, cell.y))
                let lo = Int(start[slot]), hi = Int(start[slot + 1])
                var changed = false
                for s in lo..<hi {
                    let o = obstacles + Int(items[s])
                    guard var hit = Self.sweep(o, x0, x1, skin: skin, slides: true) else { continue }
                    if hit.wasInside {
                        // Leave in the direction that `sample` found.
                        for c in 0..<Int(contactCount[i]) where contacts[i * Self.maxContacts + c].obstacle == items[s] {
                            hit.normal = -contacts[i * Self.maxContacts + c].gradient.normalized
                        }
                        hit.end = x1 + hit.push * hit.normal
                    }
                    x1 = hit.end
                    changed = true
                    // Stop the approach (no bounce), and pass the momentum on.
                    let m = Int(o.pointee.mover)
                    if m < 0 {
                        v -= min(0, v.dot(hit.normal)) * hit.normal
                    } else {
                        let arm = x1 - movers[m].center, mass = movers[m].particleMass
                        let approach = (v - movers[m].velocity(at: arm)).dot(hit.normal), lever = arm.cross(hit.normal)
                        if approach < 0 && kicks[i].mover < 0 {
                            let dv = -approach / (1 + mass * (movers[m].invMass + lever * lever * movers[m].invInertia))
                            v += dv * hit.normal
                            kicks[i] = Kick(mover: Int32(m), arm: arm, impulse: -mass * dv * hit.normal)
                        }
                    }
                }
                guard changed else { continue }
                // One wall may have pushed the particle through another. Check the final path against all walls, and
                // where it is blocked go only that far: a shorter path stays clear of those already checked.
                var stuckAt: Int32?
                for s in lo..<hi {
                    if let hit = Self.sweep(obstacles + Int(items[s]), x0, x1, skin: skin, slides: false) {
                        x1 = hit.end
                        stuckAt = obstacles[Int(items[s])].mover
                    }
                }
                if let m = stuckAt {
                    // Stuck in a wedge. The solver must not believe that it is on its way.
                    let real = (x1 - x0) / h
                    // The lost momentum goes to the body. There is room to note one body per particle.
                    let canPass = m < 0 || kicks[i].mover < 0 || kicks[i].mover == m
                    if real.lengthSquared < v.lengthSquared && canPass {
                        if m >= 0 {
                            if kicks[i].mover < 0 { kicks[i] = Kick(mover: m, arm: x1 - movers[Int(m)].center) }
                            kicks[i].impulse += movers[Int(m)].particleMass * (v - real)
                        }
                        v = real
                    }
                }
                vel[i] = v
            }
        }
        guard hasMovers else { return }
        for i in 0..<n where kicks[i].mover >= 0 { movers[Int(kicks[i].mover)].push(kicks[i].impulse, at: kicks[i].arm) }
    }

    private struct Hit {
        var end: Vec2, normal: Vec2
        /// For a particle that started inside: how far to push it out.
        var push: Float = 0, wasInside = false
    }

    /// Follows a particle from `a` to `b` past a shape, in the shape's own moving frame. Nil when it stays clear.
    ///
    /// "Sphere tracing": the distance to the surface is always a safe step, so even a wall of no thickness cannot be
    /// jumped. With `slides`, the rest of the path goes along the surface; otherwise it ends there.
    @inline(__always)
    private static func sweep(_ o: UnsafePointer<Obstacle>, _ a: Vec2, _ b: Vec2, skin: Float, slides: Bool) -> Hit? {
        let start = o.pointee.from.unapply(a), end = o.pointee.to.unapply(b)
        let path = end - start, length = path.length
        var (d, normal) = o.pointee.geometry.signedDistance(start)
        if d >= length + skin { return nil }
        if d < 0 {
            // Started inside, such as when a body was placed on top of the liquid: ease it out.
            guard slides else { return nil }
            let now = o.pointee.geometry.signedDistance(end)
            guard now.distance < skin else { return nil }
            return Hit(end: b, normal: o.pointee.to.q.rotate(now.normal), push: min(skin - now.distance, 3 * skin), wasInside: true)
        }
        let direction = length > 0 ? path / length : .zero
        var p = start, left = length
        for _ in 0..<12 {
            if d <= skin {
                guard normal.dot(direction) < 0 else { return nil }
                if !slides { return Hit(end: o.pointee.to.apply(p), normal: o.pointee.to.q.rotate(normal)) }
                var rest = left * direction
                rest -= rest.dot(normal) * normal
                return Hit(end: o.pointee.to.apply(p + rest), normal: o.pointee.to.q.rotate(normal))
            }
            let step = d - 0.5 * skin
            if step >= left { return nil }
            p += step * direction
            left -= step
            (d, normal) = o.pointee.geometry.signedDistance(p)
        }
        return Hit(end: o.pointee.to.apply(p), normal: o.pointee.to.q.rotate(normal))
    }

    // MARK: Bodies

    /// Hands the liquid's push to the bodies as a force during the next step, where it meets gravity and contacts
    /// substep by substep. A kick at the end of this step would make floating bodies tremble.
    mutating func pushBodies(_ world: World, spacing: Float, fluidDensity: Float, dt: Float, gravity: Vec2) {
        touchesMovingBody = false
        for i in 0..<movers.count {
            let m = movers[i], b = world.bodies.ptr + Int(m.body)
            guard b.pointee.type == .dynamic else {
                if b.pointee.isAwake && (m.linear != .zero || m.angular != 0) { touchesMovingBody = true }
                continue
            }
            var note = memory[m.body]
            if note.generation != b.pointee.generation { note = Memory(generation: b.pointee.generation) }
            // The solver found the motion of a heavier body of the same weight. This makes the real one follow it.
            var force = (m.ratio / dt) * m.impulse - ((1 - m.ratio) * b.pointee.mass * b.pointee.gravityScale) * gravity
            if b.pointee.mass < 0.2 * fluidDensity * m.area {
                // A cork between a stone and the water would shoot away like wet soap.
                let kick = b.pointee.invMass * dt * force.length, limit = 2 + b.pointee.linearVelocity.length
                if kick > limit { force *= limit / kick }
            }
            let torque = m.ratio * m.angularImpulse / dt
            note.force += min(1, 8 * dt) * (force - note.force)
            if !b.pointee.isAwake, (note.force - note.asleepForce).length > 0.1 * b.pointee.mass * max(gravity.length, 1) {
                world.wakeBody(m.body)
            }
            if b.pointee.isAwake {
                b.pointee.force += force
                b.pointee.torque += torque
                note.asleepForce = note.force
                note.linear = b.pointee.linearVelocity
                note.expected = note.linear + dt * (b.pointee.invMass * force + b.pointee.gravityScale * gravity)
                note.tolerance = 0.05 * dt * gravity.length + 1e-4
                // A surface under water has one particle per spacing, with a slope of about 0.4 / spacing.
                note.wetness = min(1, 2 * m.sumLinear * spacing * spacing / (0.4 * 3.5 * m.area.squareRoot() + 1e-9))
                note.step = stepCount
                if m.sumLinear > 0 || m.impulse != .zero { touchesMovingBody = true }
            }
            memory[m.body] = note
        }
    }

    // MARK: Sleep

    /// A hash (FNV-1a) of the place of every shape near the liquid. It changes when one comes, goes or moves.
    func fingerprint(_ world: World, _ bounds: AABB, _ kernel: Kernel) -> UInt64 {
        find(world, bounds.expanded(by: kernel.wallRadius))
        var hash: UInt64 = 0xcbf2_9ce4_8422_2325
        func mix(_ x: UInt32) { hash = (hash ^ UInt64(x)) &* 0x100_0000_01b3 }
        for f in 0..<found.count {
            let s = world.shapes[found[f]], xf = world.bodies[s.body].transform
            mix(UInt32(bitPattern: found[f])); mix(s.generation)
            mix(xf.p.x.bitPattern); mix(xf.p.y.bitPattern); mix(xf.q.c.bitPattern); mix(xf.q.s.bitPattern)
        }
        return hash
    }
}

extension FluidWalls.Memory: Saved {
    mutating func save(_ c: SaveCoder) {
        c.value(&generation); c.value(&force); c.value(&asleepForce); c.value(&linear); c.value(&expected)
        c.value(&tolerance); c.value(&wetness); c.value(&step)
    }
}

extension FluidWalls: Saved {
    /// What one step leaves for the next. The rest is found again in every step.
    mutating func save(_ c: SaveCoder) {
        c.value(&stepCount); c.list(memory, blank: Memory()); c.value(&touchesMovingBody)
    }
}
