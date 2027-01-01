// Wings: lift and drag at a point of a body, with a stall and a control surface.
//
// A wing knows nothing of airplanes. It pushes at its own point, from the angle and the speed at
// which the air meets that point. Put a big one near the center of mass and a small one far behind
// it, and the rest follows: the pair holds an angle of attack by itself, swings around it when
// disturbed, and drops its nose when the big one stalls. `Airfoil.swift` has the lift curve,
// `Propeller.swift` the engine that pulls the plane along.

extension Flight {
    /// A lifting surface fixed to a body.
    ///
    /// Each substep: u is the velocity of the wing's point through the air (the body's velocity,
    /// plus spin times lever, minus the wind). The angle of attack α is the angle from u up to the
    /// chord. Then lift = ½ρ·u²·S·C_L(α) at right angles to u, and drag = ½ρ·u²·S·C_D(α) against it.
    ///
    /// The chord points out of the leading edge, and counterclockwise is "up": a plane that faces
    /// +x lies the right way up. For one that faces −x, mirror it: negate the airfoil's
    /// `zeroLiftAngle` and the control angles.
    public struct Wing: Sendable, Equatable {
        /// Where the lift acts, in the body's own frame, in meters. On a real wing this is a
        /// quarter of the chord behind the leading edge.
        public var position: Vec2
        /// Which way the chord points in the body's frame, in radians from +x. A few degrees up
        /// (the angle of incidence) lets the body fly level while the wing lifts.
        public var angle: Float
        /// Seen from above, m².
        public var area: Float
        public var airfoil: Airfoil
        /// How strongly the control surface works: the change in effective angle of attack per
        /// radian of its deflection. 0.5 suits a flap of a quarter to a third of the chord, 1 a
        /// surface that turns as a whole.
        public var controlEffect: Float

        public init(position: Vec2 = .zero, angle: Float = 0, area: Float = 1, airfoil: Airfoil = Airfoil(), controlEffect: Float = 0.5) {
            self.position = position; self.angle = angle; self.area = area
            self.airfoil = airfoil; self.controlEffect = controlEffect
        }

        /// What a deflected control surface adds to the angle of attack, radians.
        public func shift(forDeflection deflection: Float) -> Float { controlEffect * deflection }

        /// C_L and C_D of this wing at an angle of attack with its control surface deflected, both
        /// in radians. A surface out in the wind also drags: 0.5·`controlEffect`·sin²δ on top.
        public func coefficients(at alpha: Float, deflection: Float = 0) -> Airfoil.Coefficients {
            var c = airfoil.coefficients(at: alpha, shift: shift(forDeflection: deflection))
            let s = _sin(deflection)
            c.drag += 0.5 * abs(controlEffect) * s * s
            return c
        }
    }

    /// A wing's handle. Safe to keep: once the wing or its body is gone, setters do nothing and
    /// getters return zero.
    public struct WingID: Hashable, Codable, Sendable { let serial: UInt32 }

    /// What a wing did in the last substep.
    public struct WingState: Sendable, Equatable {
        /// From the airflow up to the chord, radians, −π...π.
        public var angleOfAttack: Float = 0
        public var liftCoefficient: Float = 0
        public var dragCoefficient: Float = 0
        /// Past the peak of the lift curve: more angle now gives less lift.
        public var isStalled = false
        /// Speed of the wing through the air, m/s.
        public var airspeed: Float = 0
        /// Newtons, world axes.
        public var lift = Vec2.zero
        public var drag = Vec2.zero

        public init() {}
    }

    /// Fixes a wing to a body.
    ///
    /// Returns a handle that is not valid when the body does not exist or a number makes no sense
    /// (no area, or anything that is not finite). Nothing is added then: check with `isValid`.
    @discardableResult public func addWing(_ body: BodyID, _ wing: Wing) -> WingID {
        let none = WingID(serial: 0)
        guard let world, world.isValid(body), wing.area > 0, wing.area.isFinite, wing.angle.isFinite,
              wing.position.x.isFinite, wing.position.y.isFinite, wing.controlEffect.isFinite else { return none }
        var wing = wing
        wing.airfoil = wing.airfoil.sane
        let id = WingID(serial: wings.nextSerial())
        wings.entries.append(WingStore.Entry(id: id, body: body, wing: wing, chord: Rot(wing.angle)))
        world.wakeBody(body.index)
        return id
    }

    public func removeWing(_ id: WingID) {
        guard let i = wings.index(id) else { return }
        if let world, world.isValid(wings.entries[i].body) { world.wakeBody(wings.entries[i].body.index) }
        wings.entries.remove(at: i)
    }

    /// Turns a wing's control surface, in radians: an elevator, or flaps. Positive is trailing edge
    /// down, which adds lift. So a *negative* elevator on the tail pushes the tail down and the
    /// nose up. Call it as often as you like. Kept within ±60°.
    public func setDeflection(_ id: WingID, _ angle: Float) {
        guard angle.isFinite, let i = wings.index(id) else { return }
        let angle = max(-.pi / 3, min(.pi / 3, angle))
        guard wings.entries[i].deflection != angle else { return }
        wings.entries[i].deflection = angle
        if let world, world.isValid(wings.entries[i].body) { world.wakeBody(wings.entries[i].body.index) }
    }

    /// Whether the wing is still there: it was added, and neither it nor its body has been removed.
    public func isValid(_ id: WingID) -> Bool { liveWing(id) != nil }

    /// The control surface's angle, radians.
    public func deflection(_ id: WingID) -> Float { liveWing(id)?.deflection ?? 0 }
    /// The wing as it was added, or nil once it is gone.
    public func wing(_ id: WingID) -> Wing? { liveWing(id)?.wing }
    /// Angle of attack, coefficients and forces as of the last substep.
    public func wingState(_ id: WingID) -> WingState { liveWing(id)?.state ?? WingState() }

    private func liveWing(_ id: WingID) -> WingStore.Entry? {
        guard let world, let i = wings.index(id), world.isValid(wings.entries[i].body) else { return nil }
        return wings.entries[i]
    }
}

/// All wings and propellers of a world.
struct WingStore: FlightPart {
    struct Entry {
        var id: Flight.WingID
        var body: BodyID
        var wing: Flight.Wing
        /// The chord's direction in the body's frame.
        var chord: Rot
        var deflection: Float = 0
        var state = Flight.WingState()
    }

    /// In the order they were added, so that results are the same on every run.
    var entries: [Entry] = []
    var propellers: [PropellerEntry] = []
    /// Handles count up and are never reused, so a stale one matches nothing. 0 means none.
    var lastSerial: UInt32 = 0

    var isEmpty: Bool { entries.isEmpty && propellers.isEmpty }

    mutating func nextSerial() -> UInt32 {
        lastSerial += 1
        return lastSerial
    }
    func index(_ id: Flight.WingID) -> Int? { entries.firstIndex { $0.id == id } }

    mutating func apply(_ world: World, _ h: Float) {
        applyPropellers(world, h)
        var hasStale = false
        for i in entries.indices {
            entries[i].state = Flight.WingState()
            guard let b = world.flyingBody(entries[i].body) else {
                hasStale = hasStale || !world.isValid(entries[i].body)
                continue
            }
            push(&entries[i], b, world.flight, h)
        }
        if hasStale { entries.removeAll { !world.isValid($0.body) } }
    }

    /// The share of the motion across the airflow that one wing may take away in one substep.
    static let calm: Float = 0.5

    @inline(__always)
    private func push(_ e: inout Entry, _ b: UnsafeMutablePointer<Body>, _ flight: Flight, _ h: Float) {
        // Offset from the center of mass to the wing, in world axes.
        let r = b.pointee.q.rotate(e.wing.position - b.pointee.localCenter)
        let u = b.pointee.velocity(atOffset: r) - flight.air.wind, speed = u.length
        guard speed > 1e-4 else { return }
        let along = u / speed, across = along.leftPerp
        let chord = b.pointee.q.times(e.chord), nose = Vec2(chord.c, chord.s)
        let alpha = _atan2(along.cross(nose), along.dot(nose))
        let c = e.wing.coefficients(at: alpha, deflection: e.deflection)
        e.state.angleOfAttack = alpha
        e.state.liftCoefficient = c.lift
        e.state.dragCoefficient = c.drag
        e.state.isStalled = c.isStalled
        e.state.airspeed = speed

        let density = flight.airDensity(at: b.pointee.center + r)
        guard density > 0 else { return }
        let half = 0.5 * density * speed * e.wing.area   // ½ρ·u·S: a force once multiplied by u and a coefficient

        // How much the wing's point gives way to a push across and along the airflow. A push off
        // center also turns the body, so the point gives way more than the whole mass would.
        let invMass = b.pointee.invMass, invInertia = b.pointee.invInertia
        let turnAcross = r.cross(across), turnAlong = r.cross(along)
        let giveAcross = invMass + invInertia * turnAcross * turnAcross
        let giveAlong = invMass + invInertia * turnAlong * turnAlong

        // Lift works like a very stiff damper: rising by w lowers α by w/u, and so the lift by
        // ½ρ·u·S·a·w. It is also a stiff spring on the body's angle. When either is too fast for
        // the substep, the force from the start of it overshoots, and a light or fast plane shakes
        // itself to pieces. `stiffness` is the part of the motion that the push would undo; above
        // `calm`, lift and drag are both scaled down to it. Everything that flies at a sensible
        // speed is far below, and gets exactly the forces of the formulas.
        let slope = max(e.wing.airfoil.liftSlope, 2)
        let damper = slope * giveAcross
        let spring = h * speed * invInertia * (slope * max(0, -turnAcross) + (abs(c.lift) + c.drag) * r.length)
        let stiffness = h * half * (damper + spring)
        let scale = stiffness > Self.calm ? Self.calm / stiffness : 1

        // Drag from the speed at the end of the substep, by the engine's one implicit formula. The
        // impulse is worked out from that speed, not as a difference of two nearly equal ones,
        // which 32-bit numbers would blur.
        let slowed = airDragged(Vec2(speed, 0), wind: .zero, k: half * c.drag / speed * giveAlong, h: h).x
        let dragImpulse = along * (-scale * h * half / speed * slowed * slowed * c.drag)
        let liftImpulse = across * (scale * h * half * speed * c.lift)
        b.pointee.applyImpulse(liftImpulse + dragImpulse, atOffset: r)
        e.state.lift = liftImpulse / h
        e.state.drag = dragImpulse / h
    }

    func lastForces(on id: BodyID) -> FlightForces {
        var f = FlightForces()
        for e in entries where e.body == id { f.lift += e.state.lift; f.drag += e.state.drag }
        for p in propellers where p.body == id { f.thrust += p.force }
        return f
    }
}
