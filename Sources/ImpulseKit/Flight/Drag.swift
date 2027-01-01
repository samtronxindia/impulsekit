// Bodies that feel the air: drag, and the lift of a spinning ball.
//
// A body feels nothing until it is given a drag area. Then, every substep, the air slows its
// motion through the air (so wind carries it along) with F = ½ρ·CdA·u², by the one formula in
// `Air.swift`.
//
// A ball can also be told to feel its spin (the Magnus effect). Its surface drags air round with
// it, throws that air to one side, and is pushed to the other: backspin holds a ball up, topspin
// pulls it down. That push is always across the motion through the air, so it bends the path and
// never changes the speed. The code takes that literally and turns the velocity.

extension Flight {
    /// Makes a body feel the air, or stop feeling it.
    ///
    /// - Parameters:
    ///   - area: drag coefficient times frontal area, Cd·A, in m². A ball has Cd ≈ 0.47, so a
    ///     22 cm ball has 0.47 × π·0.11² ≈ 0.018; `ballDragArea` works it out. Nil or 0 takes the
    ///     drag off again.
    ///   - center: where the air pushes, in the body's own frame. Nil is the center of mass, and
    ///     then drag never turns the body. Put it behind the center of mass, as fins and
    ///     feathers do, and the body swings to point into the wind like a dart.
    public func setDrag(_ id: BodyID, area: Float?, center: Vec2? = nil) {
        let area = area.map { $0 > 0 && $0.isFinite ? $0 : 0 } ?? 0
        change(id) { $0.area = area; $0.center = area > 0 ? center : nil }
    }

    /// The body's Cd·A in m², or 0 when it does not feel the air.
    public func dragArea(of id: BodyID) -> Float {
        drag.entries.first { $0.body == id }?.area ?? 0
    }

    /// Makes a round body feel its spin, or stop feeling it.
    ///
    /// The lift is ½ρ·πr²·C_L·u² at right angles to the motion through the air, where C_L comes from
    /// `spinLiftCoefficient(r·ω/u)`. For a ball flying to the right, a positive (counterclockwise)
    /// spin is backspin and lifts it. The air also slows the spin, a little: a baseball at 45 m/s
    /// loses about 3% of it per second.
    ///
    /// The body's own `angularVelocity` is the spin. The engine limits that to an eighth of a turn
    /// per substep: 188 rad/s when stepping at 1/60 s, 377 rad/s (3,600 rpm) at 1/120 s.
    ///
    /// - Parameter radius: of the ball, in meters. Nil or 0 takes the effect off again.
    public func setSpinLift(_ id: BodyID, radius: Float?) {
        let radius = radius.map { $0 > 0 && $0.isFinite ? $0 : 0 } ?? 0
        change(id) { $0.spinRadius = radius }
    }

    /// The radius given to `setSpinLift`, or 0 when the body does not feel its spin.
    public func spinLiftRadius(of id: BodyID) -> Float {
        drag.entries.first { $0.body == id }?.spinRadius ?? 0
    }

    /// Edits a body's entry, adding or dropping it as needed.
    private func change(_ id: BodyID, _ edit: (inout DragStore.Entry) -> Void) {
        guard let world, world.isValid(id) else { return }
        let i = drag.entries.firstIndex { $0.body == id }
        var entry = i.map { drag.entries[$0] } ?? DragStore.Entry(body: id)
        edit(&entry)
        if entry.feelsNothing {
            if let i { drag.entries.remove(at: i) }
            return
        }
        if let i { drag.entries[i] = entry } else { drag.entries.append(entry) }
        world.wakeBody(id.index)
    }

    // MARK: Numbers for balls

    /// Cd·A of a ball in m²: `coefficient`·π·r². 0.47 is a smooth ball at everyday speeds. Seams,
    /// dimples and high speed lower it: about 0.35 for a baseball, 0.25 for a golf ball.
    public static func ballDragArea(radius: Float, coefficient: Float = 0.47) -> Float {
        coefficient * .pi * radius * radius
    }

    /// The speed at which drag holds up the whole weight, √(2mg / ρ·CdA), in m/s. Infinite
    /// without air or without drag.
    public static func terminalSpeed(mass: Float, dragArea: Float, density: Float = 1.225, gravity: Float = 9.81) -> Float {
        guard density > 0, dragArea > 0 else { return .infinity }
        return (2 * mass * gravity / (density * dragArea)).squareRoot()
    }

    /// C_L of a spinning ball, from its spin ratio S = r·ω/u: how fast the surface moves compared
    /// with the ball. C_L = S / (0.4 + 2.32·|S|), with the sign of the spin.
    ///
    /// This is a smooth curve for baseballs. For the usual S of 0.1 to 0.3 it is within 0.03 of
    /// the fit by Sawicki, Hubbard and Stronge (0.09 + 0.6·S). It levels off at 0.43, because a
    /// ball can only throw so much air aside however fast it spins.
    public static func spinLiftCoefficient(_ ratio: Float) -> Float {
        guard !ratio.isNaN else { return 0 }
        // Beyond this it is flat, and infinity would divide by itself.
        let s = max(-1e6, min(1e6, ratio))
        return s / (0.4 + 2.32 * abs(s))
    }

    /// A spin for `predictPath`: the ball's size and how fast it turns.
    public struct Spin: Sendable {
        /// Meters.
        public var radius: Float
        /// rad/s, counterclockwise. Backspin for a ball flying to the right.
        public var rate: Float
        /// Moment of inertia in kg·m², which decides how fast the air slows the spin: use
        /// `world.inertia(id)`. 0 keeps the spin as it is.
        public var inertia: Float

        public init(radius: Float, rate: Float, inertia: Float = 0) {
            self.radius = radius; self.rate = rate; self.inertia = inertia
        }

        /// One substep: turns `v` and slows `rate`. Bodies and predictions both use this one
        /// function, so that they agree.
        mutating func apply(to v: Vec2, wind: Vec2, density: Float, invMass: Float, h: Float) -> Vec2 {
            let u = v - wind, speed = u.length
            guard speed > 1e-6, rate != 0 else { return v }
            let push = 0.5 * density * .pi * radius * radius * speed // Times C·u it is a force.
            // Lift across the motion turns it at the rate a/u, and leaves its length alone. So turn
            // it by that angle, instead of adding a sideways velocity, which would make it longer
            // every time. At most a quarter turn, or a feather would face a random way.
            let angle = h * invMass * push * spinLiftCoefficient(radius * rate / speed)
            let turned = Rot(max(-0.5 * .pi, min(0.5 * .pi, angle))).rotate(u)
            // The air's grip on the surface: a torque of ½ρ·πr²·r·C_M·u² with C_M = 0.02·S. Solved
            // implicitly, so the spin fades but never reverses. 0.02 gives a baseball the 20 to 25 s
            // at 45 m/s that Nathan works out from measured golf balls ("The Spin Decay of a Baseball").
            if inertia > 0 { rate /= 1 + h * push * 0.02 * radius * radius / inertia }
            return wind + turned
        }
    }
}

struct DragStore: FlightPart {
    struct Entry {
        var body: BodyID
        /// Cd·A, m². 0 for none.
        var area: Float = 0
        /// Where the air pushes, body frame. Nil for the center of mass.
        var center: Vec2?
        /// Radius of a ball that feels its spin, meters. 0 for none.
        var spinRadius: Float = 0
        /// The forces of the last substep, newtons.
        var force = Vec2.zero
        var lift = Vec2.zero

        var feelsNothing: Bool { area == 0 && spinRadius == 0 }
    }

    /// In the order they were added, so that results are the same on every run.
    var entries: [Entry] = []

    var isEmpty: Bool { entries.isEmpty }

    mutating func apply(_ world: World, _ h: Float) {
        let flight = world.flight, air = flight.air
        var hasStale = false
        for i in entries.indices {
            entries[i].force = .zero
            entries[i].lift = .zero
            guard let b = world.flyingBody(entries[i].body) else {
                hasStale = hasStale || !world.isValid(entries[i].body)
                continue
            }
            guard air.density > 0 else { continue }
            let density = flight.airDensity(at: b.pointee.center)
            if entries[i].spinRadius > 0 { entries[i].lift = applySpin(b, entries[i].spinRadius, density, air.wind, h) }
            guard entries[i].area > 0 else { continue }
            // Offset from the center of mass to where the air pushes, in world axes.
            let r = entries[i].center.map { b.pointee.q.rotate($0 - b.pointee.localCenter) } ?? .zero
            let before = b.pointee.velocity(atOffset: r)
            let n = (before - air.wind).normalized
            // Pushing off center also turns the body, so the point gives way more easily than the
            // whole mass would: 1/m + (r × n)²/I. Without this an off-center push overshoots.
            let lever = r.cross(n)
            let give = b.pointee.invMass + b.pointee.invInertia * lever * lever
            guard give > 0 else { continue }
            let after = airDragged(before, wind: air.wind, k: 0.5 * density * entries[i].area * give, h: h)
            let impulse = (after - before) / give
            b.pointee.applyImpulse(impulse, atOffset: r)
            entries[i].force = impulse / h
        }
        if hasStale { entries.removeAll { !world.isValid($0.body) } }
    }

    /// Bends the ball's path and slows its spin. Returns the lift, in newtons.
    private func applySpin(_ b: UnsafeMutablePointer<Body>, _ radius: Float, _ density: Float, _ wind: Vec2, _ h: Float) -> Vec2 {
        guard b.pointee.invMass > 0 else { return .zero }
        var spin = Flight.Spin(radius: radius, rate: b.pointee.angularVelocity, inertia: b.pointee.inertia)
        let before = b.pointee.linearVelocity
        let after = spin.apply(to: before, wind: wind, density: density, invMass: b.pointee.invMass, h: h)
        b.pointee.linearVelocity = after
        b.pointee.angularVelocity = spin.rate
        return (after - before) * (b.pointee.mass / h)
    }

    func lastForces(on id: BodyID) -> FlightForces {
        guard let entry = entries.first(where: { $0.body == id }) else { return FlightForces() }
        return FlightForces(drag: entry.force, lift: entry.lift)
    }
}

extension World {
    /// Predicts the flight of a spinning ball. As `predictPath(_:)`, with the lift of
    /// `Flight.setSpinLift` added: a ball launched the same way passes through these points.
    ///
    /// A loop of its own, because the plain one has no use for a spin.
    public func predictPath(_ q: PathQuery, spin: Flight.Spin) -> PredictedPath {
        guard spin.rate != 0, spin.rate.isFinite, spin.radius > 0, spin.radius.isFinite, q.mass > 0, flight.air.density > 0,
              q.dt > 0, q.dt.isFinite, q.duration > 0, !q.duration.isNaN, q.position.x.isFinite, q.position.y.isFinite,
              q.velocity.x.isFinite, q.velocity.y.isFinite else { return predictPath(q) }
        let n = max(1, substeps), h = q.dt / Float(n)
        let count = Int(min((q.duration / q.dt).rounded(.up), 20_000))
        let wind = flight.air.wind, invMass = 1 / q.mass
        var spin = spin, p = q.position, v = q.velocity
        var path = PredictedPath()
        path.points.reserveCapacity(count + 1)
        path.points.append(PathPoint(time: 0, position: p, velocity: v))
        for i in 1...count {
            let from = p
            for _ in 0..<n {
                let density = flight.airDensity(at: p)
                v = spin.apply(to: v, wind: wind, density: density, invMass: invMass, h: h)
                v = airDragged(v, wind: wind, k: 0.5 * density * q.dragArea * invMass, h: h)
                v += h * q.gravityScale * flight.gravity(at: p)
                p += h * v
            }
            if q.stopsAtShapes, let hit = rayCast(from: from, to: p, mask: q.mask) {
                path.points.append(PathPoint(time: (Float(i - 1) + hit.fraction) * q.dt, position: hit.point, velocity: v))
                path.hit = hit
                break
            }
            path.points.append(PathPoint(time: Float(i) * q.dt, position: p, velocity: v))
        }
        return path
    }
}
