// Propellers: thrust that fades as the plane gets faster.

extension Flight {
    /// A propeller fixed to a body.
    ///
    /// Thrust = throttle · `staticThrust` · (ρ / 1.225) · (1 − u/`topSpeed`), where u is the airspeed
    /// along the propeller's axis. It pulls hardest at rest. At its top speed the blades meet the
    /// air at no angle and pull no more; beyond that it runs free. Thin air gives it less to push on.
    public struct Propeller: Sendable, Equatable {
        /// Where it pulls, in the body's own frame, meters.
        public var position: Vec2
        /// Which way it pulls, in radians from the body's +x.
        public var angle: Float
        /// Newtons at rest, at full throttle, in air of 1.225 kg/m³.
        public var staticThrust: Float
        /// Airspeed where the thrust has faded to nothing, m/s.
        public var topSpeed: Float

        public init(position: Vec2 = .zero, angle: Float = 0, staticThrust: Float, topSpeed: Float) {
            self.position = position; self.angle = angle
            self.staticThrust = staticThrust; self.topSpeed = topSpeed
        }

        /// The density that `staticThrust` is quoted for: sea level.
        public static let ratedDensity: Float = 1.225

        /// Newtons at an airspeed along the axis (m/s), a throttle (0...1) and an air density (kg/m³).
        public func thrust(airspeed: Float, throttle: Float = 1, density: Float = ratedDensity) -> Float {
            let fade = max(0, min(1, 1 - airspeed / topSpeed))
            return max(0, min(1, throttle)) * staticThrust * (max(0, density) / Self.ratedDensity) * fade
        }
    }

    /// A propeller's handle. Safe to keep after the propeller or its body is gone.
    public struct PropellerID: Hashable, Codable, Sendable { let serial: UInt32 }

    /// Fixes a propeller to a body. It stands still until `setThrottle`.
    ///
    /// Returns a handle that is not valid when the body does not exist or a number makes no sense
    /// (no thrust, no top speed, or anything that is not finite). Nothing is added then: check
    /// with `isValid`.
    @discardableResult public func addPropeller(_ body: BodyID, _ propeller: Propeller) -> PropellerID {
        guard let world, world.isValid(body), propeller.staticThrust > 0, propeller.staticThrust.isFinite,
              propeller.topSpeed > 0, propeller.topSpeed.isFinite, propeller.angle.isFinite,
              propeller.position.x.isFinite, propeller.position.y.isFinite else { return PropellerID(serial: 0) }
        let id = PropellerID(serial: wings.nextSerial())
        wings.propellers.append(PropellerEntry(id: id, body: body, propeller: propeller, axis: Rot(propeller.angle).rotate(Vec2(1, 0))))
        return id
    }

    public func removePropeller(_ id: PropellerID) {
        wings.propellers.removeAll { $0.id == id }
    }

    /// Whether the propeller is still there: it was added, and neither it nor its body has been removed.
    public func isValid(_ id: PropellerID) -> Bool {
        guard let world, let p = wings.propellers.first(where: { $0.id == id }) else { return false }
        return world.isValid(p.body)
    }

    /// 0 is off, 1 full power.
    public func setThrottle(_ id: PropellerID, _ throttle: Float) {
        guard throttle.isFinite, let i = wings.propellers.firstIndex(where: { $0.id == id }) else { return }
        let throttle = max(0, min(1, throttle))
        guard wings.propellers[i].throttle != throttle else { return }
        wings.propellers[i].throttle = throttle
        if let world, world.isValid(wings.propellers[i].body) { world.wakeBody(wings.propellers[i].body.index) }
    }

    public func throttle(_ id: PropellerID) -> Float {
        guard let world, let p = wings.propellers.first(where: { $0.id == id }), world.isValid(p.body) else { return 0 }
        return p.throttle
    }
}

struct PropellerEntry {
    var id: Flight.PropellerID
    var body: BodyID
    var propeller: Flight.Propeller
    /// Unit vector of the pull, body frame.
    var axis: Vec2
    var throttle: Float = 0
    /// The thrust of the last substep, newtons.
    var force = Vec2.zero
}

extension WingStore {
    mutating func applyPropellers(_ world: World, _ h: Float) {
        var hasStale = false
        for i in propellers.indices {
            propellers[i].force = .zero
            guard let b = world.flyingBody(propellers[i].body) else {
                hasStale = hasStale || !world.isValid(propellers[i].body)
                continue
            }
            let p = propellers[i]
            guard p.throttle > 0 else { continue }
            let r = b.pointee.q.rotate(p.propeller.position - b.pointee.localCenter), axis = b.pointee.q.rotate(p.axis)
            let airspeed = (b.pointee.velocity(atOffset: r) - world.flight.air.wind).dot(axis)
            let thrust = p.propeller.thrust(airspeed: airspeed, throttle: p.throttle, density: world.flight.airDensity(at: b.pointee.center + r))
            // However light the plane, one substep may at most bring it to the top speed.
            let lever = r.cross(axis), give = b.pointee.invMass + b.pointee.invInertia * lever * lever
            let impulse = min(h * thrust, max(0, p.propeller.topSpeed - airspeed) / max(give, 1e-20))
            b.pointee.applyImpulse(impulse * axis, atOffset: r)
            propellers[i].force = (impulse / h) * axis
        }
        if hasStale { propellers.removeAll { !world.isValid($0.body) } }
    }
}
