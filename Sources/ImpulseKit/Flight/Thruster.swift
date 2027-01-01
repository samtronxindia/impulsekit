// Rocket engines, and fuel that burns away.
//
// A rocket pushes itself forward by throwing part of itself backward. Burning ṁ kilograms per
// second and throwing them out at the exhaust speed vₑ gives a thrust of F = ṁ·vₑ. The rocket gets
// lighter as it goes, so the same thrust speeds it up more and more, and a whole burn changes the
// speed by Δv = vₑ·ln(m₀/m₁): the rocket equation. None of that formula is in the code. It
// comes out of the two lines in `apply` that push and that burn.
//
// Stages need nothing special: make each one a body with its own fuel and thruster, hold them
// together with a `weld` joint, and remove the joint to let the empty one go.

extension Flight {
    /// A rocket engine fixed to a body. Written `Flight.Thruster` from outside.
    public struct Thruster: Sendable, Equatable {
        /// Where it pushes, in the body's own frame. Off center, it also turns the body.
        public var position: Vec2
        /// Which way it pushes the body, in the body's own frame. The flame points the other way.
        public var direction: Vec2
        /// Newtons at full throttle.
        public var maxThrust: Float
        /// How fast the exhaust leaves, m/s: the measure of a good engine. Thrust F burns F / exhaustSpeed
        /// kilograms per second. Infinity burns nothing, for a push that needs no fuel.
        public var exhaustSpeed: Float
        /// How far the engine can be tilted for steering, radians either way.
        public var maxGimbal: Float

        public init(position: Vec2 = .zero, direction: Vec2 = Vec2(0, 1), maxThrust: Float,
                    exhaustSpeed: Float = .infinity, maxGimbal: Float = 0) {
            self.position = position; self.direction = direction; self.maxThrust = maxThrust
            self.exhaustSpeed = exhaustSpeed; self.maxGimbal = maxGimbal
        }
    }

    /// Handle to a thruster. After the thruster or its body is removed, setters do nothing and
    /// getters give zero.
    public struct ThrusterID: Hashable, Codable, Sendable { let serial: UInt32 }

    // MARK: Thrusters

    /// Fixes a rocket engine to a body. It is off until `setThrottle`.
    ///
    /// Returns a handle that is not valid when the body does not exist or a number makes no sense
    /// (not finite, a negative thrust, no direction, an exhaust speed that is not above zero).
    @discardableResult public func addThruster(_ body: BodyID, _ thruster: Thruster) -> ThrusterID {
        var t = thruster
        t.direction = t.direction.normalized
        guard let world, world.isValid(body), t.position.x.isFinite, t.position.y.isFinite,
              abs(t.direction.length - 1) < 0.01, t.maxThrust >= 0, t.maxThrust.isFinite, t.exhaustSpeed > 0 else {
            return ThrusterID(serial: 0)
        }
        t.maxGimbal = t.maxGimbal.isFinite ? abs(t.maxGimbal) : 0
        thrusters.lastSerial += 1
        let id = ThrusterID(serial: thrusters.lastSerial)
        thrusters.entries.append(ThrusterStore.Entry(id: id, body: body, thruster: t))
        return id
    }

    public func removeThruster(_ id: ThrusterID) { thrusters.entries.removeAll { $0.id == id } }

    /// Whether the thruster is still there: it was added, and neither it nor its body has been removed.
    public func isValid(_ id: ThrusterID) -> Bool { live(id) != nil }

    /// 0 is off, 1 is full thrust. Can be set every frame. Lighting the engine wakes the body.
    public func setThrottle(_ id: ThrusterID, _ throttle: Float) {
        guard let i = live(id), !throttle.isNaN else { return }
        let new = max(0, min(1, throttle)), old = thrusters.entries[i].throttle
        thrusters.entries[i].throttle = new
        if new > 0 && new != old { world?.wakeBody(thrusters.entries[i].body.index) }
    }
    public func throttle(_ id: ThrusterID) -> Float { live(id).map { thrusters.entries[$0].throttle } ?? 0 }

    /// Tilts the thrust by an angle in radians, counterclockwise, up to the thruster's `maxGimbal`
    /// either way. With the engine at the tail this swings the nose the other way: clockwise.
    public func setGimbal(_ id: ThrusterID, _ angle: Float) {
        guard let i = live(id), !angle.isNaN else { return }
        let most = thrusters.entries[i].thruster.maxGimbal
        thrusters.entries[i].gimbal = max(-most, min(most, angle))
    }
    public func gimbal(_ id: ThrusterID) -> Float { live(id).map { thrusters.entries[$0].gimbal } ?? 0 }

    /// The push in the last substep, newtons, in world axes. Zero when off or out of fuel.
    public func thrust(_ id: ThrusterID) -> Vec2 { live(id).map { thrusters.entries[$0].force } ?? .zero }

    private func live(_ id: ThrusterID) -> Int? {
        guard let world else { return nil }
        return thrusters.entries.firstIndex { $0.id == id && world.isValid($0.body) }
    }

    // MARK: Fuel

    /// Puts fuel on board a body, in place of what it had. All the thrusters on the body use it.
    ///
    /// Fuel counts toward the body's mass and inertia, and both fall as it burns. Filling a tank
    /// changes the mass but not the velocity.
    /// - Parameters:
    ///   - kilograms: 0 empties the tank.
    ///   - point: where the fuel sits, in the body's own frame. The body's balance then shifts as
    ///     it burns. Nil spreads it evenly through the body, and the balance stays where it is.
    public func setFuel(_ id: BodyID, _ kilograms: Float, at point: Vec2? = nil) {
        guard let world, world.isValid(id), kilograms.isFinite else { return }
        if let point, !(point.x.isFinite && point.y.isFinite) { return }
        world.bodies[id.index].fuel = max(0, kilograms)
        world.bodies[id.index].fuelPoint = point
        world.updateMass(id.index)
        world.wakeBody(id.index)
    }

    /// Kilograms of fuel left on a body.
    public func fuel(_ id: BodyID) -> Float {
        guard let world, world.isValid(id) else { return 0 }
        return world.bodies[id.index].fuel
    }

    /// The rocket equation, Δv = vₑ·ln(m₀/m₁): how much speed a burn gives in empty space, m/s.
    ///
    /// It does not ask how hard or how long the engine burned. Only the exhaust speed and the
    /// ratio of the masses before and after count, so ten times the fuel gives far less than ten
    /// times the speed.
    public static func deltaV(exhaustSpeed: Float, fullMass: Float, emptyMass: Float) -> Float {
        guard exhaustSpeed > 0, emptyMass > 0, fullMass > emptyMass, fullMass.isFinite else { return 0 }
        return exhaustSpeed * _log(fullMass / emptyMass)
    }
}

struct ThrusterStore: FlightPart {
    struct Entry {
        var id: Flight.ThrusterID
        var body: BodyID
        var thruster: Flight.Thruster
        var throttle: Float = 0
        /// Radians.
        var gimbal: Float = 0
        /// The force of the last substep, newtons.
        var force = Vec2.zero
    }

    /// In the order they were added, so that results are the same on every run.
    var entries: [Entry] = []
    /// Never reused, which is what makes a stale handle harmless. 0 is no thruster.
    var lastSerial: UInt32 = 0

    var isEmpty: Bool { entries.isEmpty }

    mutating func apply(_ world: World, _ h: Float) {
        var hasStale = false
        for i in entries.indices {
            entries[i].force = .zero
            let id = entries[i].body, throttle = entries[i].throttle
            guard let b = world.flyingBody(id) else {
                hasStale = hasStale || !world.isValid(id)
                continue
            }
            let t = entries[i].thruster
            guard throttle > 0, t.maxThrust > 0 else { continue }

            // The impulse of this substep, and the fuel it costs. The last drops give a shorter push.
            var impulse = throttle * t.maxThrust * h
            var burned: Float = 0
            if t.exhaustSpeed < .infinity {
                burned = min(impulse / t.exhaustSpeed, b.pointee.fuel)
                guard burned > 0 else { continue }
                impulse = burned * t.exhaustSpeed
            }
            // A push past the engine's speed limit would be cut off anyway. Cutting it here keeps
            // an absurd thrust on a feather from overflowing.
            impulse = min(impulse, 2 * K.maxSpeed * b.pointee.mass)

            let push = b.pointee.q.rotate(entries[i].gimbal == 0 ? t.direction : Rot(entries[i].gimbal).rotate(t.direction))
            b.pointee.applyImpulse(impulse * push, atOffset: b.pointee.q.rotate(t.position - b.pointee.localCenter))
            if burned > 0 { world.burnFuel(id.index, burned) }
            // A running engine is not at rest, even when it is too weak to lift anything.
            b.pointee.sleepTime = 0
            entries[i].force = impulse / h * push
        }
        if hasStale { entries.removeAll { !world.isValid($0.body) } }
    }

    func lastForces(on id: BodyID) -> FlightForces {
        var f = FlightForces()
        for e in entries where e.body == id { f.thrust += e.force }
        return f
    }
}

// MARK: - Mass that changes during a step

extension World {
    /// How far the balance may move before `center` follows, meters.
    private static var balanceSlack: Float { 0.001 }

    /// Takes fuel off a body in the middle of a step, leaving its motion as it is: the fuel left
    /// with the velocity the body had, and the push of throwing it out has been given already.
    func burnFuel(_ i: Int32, _ kilograms: Float) {
        let b = bodies.ptr + Int(i)
        b.pointee.fuel = max(0, b.pointee.fuel - kilograms)
        let m = massData(i)
        setMass(i, m.mass, m.inertia)

        // Moving the center of mass by less than a coordinate can resolve would round to nothing
        // and make the body creep. So let the shift add up to a millimeter and then move it.
        let shift = m.center - b.pointee.localCenter
        guard shift.length > Self.balanceSlack else { return }
        let moved = b.pointee.q.rotate(shift)
        b.pointee.localCenter = m.center
        b.pointee.center += moved
        // Where the step started, for the new center too: swept collision compares the two.
        b.pointee.center0 += b.pointee.q0.rotate(shift)
        // The same motion, as seen from the new center.
        b.pointee.linearVelocity += cross(b.pointee.angularVelocity, moved)
        updateExtents(i)
    }
}

extension MassData {
    /// This body with fuel on board: at a point, or, for nil, spread the way the body's own mass is.
    func adding(fuel: Float, at point: Vec2?) -> MassData {
        let total = mass + fuel
        guard let point else { return MassData(mass: total, center: center, inertia: inertia * (total / mass)) }
        let d = point - center
        // Two masses a distance d apart balance at d·fuel/total, and add (m·f/total)·d² to the inertia.
        return MassData(mass: total, center: center + d * (fuel / total), inertia: inertia + mass * (fuel / total) * d.lengthSquared)
    }
}
