/// Flight: the air, planets, and the forces that fly things. Reach it as `world.flight`.
///
/// It is off until used. A world with no planets and no flight parts (drag, wings, thrusters)
/// steps exactly as it did before this existed, at no cost.
///
/// How it fits into a step: at the start of every substep, before gravity, each flight part looks
/// at its bodies' velocities and changes them (see `World.integrateVelocities`). Forces that depend
/// on speed, as all of these do, must be worked out per substep; a force handed to `applyForce`
/// once per step would be a whole step out of date.
///
/// Reading guide:
/// - `Air.swift`: density, thinning with height, wind, and the one drag formula.
/// - `Planet.swift`: gravity toward a point.
/// - `Drag.swift`: bodies that feel the air.
/// - `Wing.swift`: lift, stall, control surfaces, propellers.
/// - `Thruster.swift`: rocket engines and fuel.
/// - `Prediction.swift`: where a thrown thing will go.
public final class Flight {
    /// Set by the world that owns this.
    weak var world: World?

    /// The air everything flies through. A vacuum until you set it.
    public var air = Air() {
        didSet {
            // Sleeping bodies must feel a new wind. Small changes (a gusty slider) are left alone.
            if air.density != oldValue.density || (air.wind - wakeWind).length > 0.1 { wakeWind = air.wind; world?.wakeAll() }
        }
    }
    /// The wind that last woke the bodies.
    private var wakeWind = Vec2.zero

    /// Planets pull on every dynamic body, on top of `world.gravity`. For a world that is all
    /// planets, set `world.gravity = .zero`.
    public var planets: [Planet] = [] {
        didSet { if planets != oldValue { world?.wakeAll() } }
    }

    /// In a world without planets, altitude is measured up from this y.
    public var groundLevel: Float = 0

    // The parts. Each lives in its own file and keeps its own list.
    var drag = DragStore()
    var wings = WingStore()
    var thrusters = ThrusterStore()

    init() {}

    /// Whether any part has work to do in a substep.
    @inline(__always) var hasParts: Bool { !(drag.isEmpty && wings.isEmpty && thrusters.isEmpty) }

    /// Runs every part for one substep of length `h`. Thrust first, then lift, then drag.
    func applyParts(_ world: World, _ h: Float) {
        if !thrusters.isEmpty { thrusters.apply(world, h) }
        if !wings.isEmpty { wings.apply(world, h) }
        if !drag.isEmpty { drag.apply(world, h) }
    }

    // MARK: The field: what a point in space feels

    /// The pull of all planets at a point, m/s². Does not include `world.gravity`.
    @inline(__always) func planetGravity(at p: Vec2) -> Vec2 {
        var g = Vec2.zero
        for planet in planets { g += planet.gravity(at: p) }
        return g
    }

    /// Acceleration of free fall at a point, m/s²: `world.gravity` plus the pull of every planet.
    public func gravity(at p: Vec2) -> Vec2 {
        (world?.gravity ?? .zero) + planetGravity(at: p)
    }

    /// The planet whose ground is nearest to a point.
    public func nearestPlanet(to p: Vec2) -> Planet? {
        planets.min { $0.altitude(at: p) < $1.altitude(at: p) }
    }

    /// Height above the ground: above the nearest planet's surface, or above `groundLevel` when
    /// there are no planets.
    public func altitude(at p: Vec2) -> Float {
        if let planet = nearestPlanet(to: p) { return planet.altitude(at: p) }
        return (p - Vec2(0, groundLevel)).dot(up(at: p))
    }

    /// Unit vector away from the ground: away from the nearest planet, or against `world.gravity`.
    /// Straight up the screen when there is neither.
    public func up(at p: Vec2) -> Vec2 {
        if let planet = nearestPlanet(to: p) {
            let away = (p - planet.center).normalized
            return away == .zero ? Vec2(0, 1) : away
        }
        let against = (-(world?.gravity ?? .zero)).normalized
        return against == .zero ? Vec2(0, 1) : against
    }

    /// Air density at a point, kg/m³.
    public func airDensity(at p: Vec2) -> Float {
        guard air.density > 0 else { return 0 }
        return air.scaleHeight > 0 ? air.density(atAltitude: altitude(at: p)) : air.density
    }

    // MARK: Readout

    /// The forces of flight on a body as of the last substep, in newtons, for arrows and readouts.
    /// Contacts and joints are not part of it.
    public func forces(on id: BodyID) -> FlightForces {
        guard let world, world.isValid(id) else { return FlightForces() }
        let b = world.bodies[id.index]
        var f = drag.lastForces(on: id) + wings.lastForces(on: id) + thrusters.lastForces(on: id)
        if b.type == .dynamic { f.gravity = b.mass * b.gravityScale * gravity(at: b.center) }
        return f
    }
}

/// The forces of flight on one body, in newtons, in world axes.
public struct FlightForces: Sendable, Equatable {
    /// Weight: mass times free-fall acceleration.
    public var gravity = Vec2.zero
    /// Against the motion through the air.
    public var drag = Vec2.zero
    /// Across the motion through the air: wings, and spin.
    public var lift = Vec2.zero
    public var thrust = Vec2.zero

    public init(gravity: Vec2 = .zero, drag: Vec2 = .zero, lift: Vec2 = .zero, thrust: Vec2 = .zero) {
        self.gravity = gravity; self.drag = drag; self.lift = lift; self.thrust = thrust
    }

    public var total: Vec2 { gravity + drag + lift + thrust }

    public static func + (a: FlightForces, b: FlightForces) -> FlightForces {
        FlightForces(gravity: a.gravity + b.gravity, drag: a.drag + b.drag, lift: a.lift + b.lift, thrust: a.thrust + b.thrust)
    }
}

/// What every flight part does. A part is a list of things attached to bodies (drag settings,
/// wings, thrusters) plus the rule that turns them into forces.
protocol FlightPart {
    /// Nothing attached, so the step can skip this part.
    var isEmpty: Bool { get }
    /// Changes body velocities for one substep of length `h`, and remembers the forces it used.
    /// Entries whose body has been removed are dropped here.
    mutating func apply(_ world: World, _ h: Float)
    /// What this part did to a body in the last substep. `gravity` stays zero.
    func lastForces(on id: BodyID) -> FlightForces
}

extension World {
    /// For flight parts: the body's slot, if flight forces may act on it now. That is, it exists,
    /// is dynamic, and is awake. A part that should act on a sleeping body wakes it when it is
    /// switched on, with `wakeBody`, not in every substep.
    @inline(__always) func flyingBody(_ id: BodyID) -> UnsafeMutablePointer<Body>? {
        guard isValid(id) else { return nil }
        let b = bodies.ptr + Int(id.index)
        return b.pointee.type == .dynamic && b.pointee.isAwake ? b : nil
    }
}

extension Flight {
    /// Before the world's bodies, because setting the air or the planets may wake those.
    func save(_ c: SaveCoder) {
        var a = air, woken = wakeWind, p = planets
        c.value(&a); c.value(&woken); c.list(&p, blank: Planet(radius: 1))
        if c.isReading { air = a; wakeWind = woken; planets = p }
        c.value(&groundLevel)
        c.list(&drag.entries, blank: .blank)
        c.list(&wings.entries, blank: .blank); c.list(&wings.propellers, blank: .blank); c.value(&wings.lastSerial)
        c.list(&thrusters.entries, blank: .blank); c.value(&thrusters.lastSerial)
    }
}
