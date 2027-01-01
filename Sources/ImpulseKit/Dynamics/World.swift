public struct ContactInfo: Sendable {
    public var shapeA: ShapeID
    public var shapeB: ShapeID
    public var bodyA: BodyID
    public var bodyB: BodyID
    public var manifold: Manifold
}

public struct ContactEvent: Sendable {
    public enum Kind: UInt8, Sendable { case begin, end, sensorBegin, sensorEnd
        /// Touched faster than `World.hitSpeedThreshold`.
        case hit }
    public var kind: Kind
    public var shapeA: ShapeID
    public var shapeB: ShapeID
    /// For begin and hit.
    public var point: Vec2 = .zero
    public var normal: Vec2 = .zero
    /// Approach speed in m/s, for hit.
    public var speed: Float = 0
}

/// Milliseconds per phase of the last step, and counts.
public struct StepStats: Sendable {
    public var total: Double = 0
    public var broadPhase: Double = 0
    public var narrowPhase: Double = 0
    public var solver: Double = 0
    public var continuous: Double = 0
    public var fluid: Double = 0
    public var bodies = 0, awakeBodies = 0, shapes = 0, contacts = 0, touchingContacts = 0, joints = 0, particles = 0, islands = 0
    public init() {}
}

/// Read-only view of a shape, for drawing.
public struct ShapeInfo: Sendable {
    public var id: ShapeID
    public var body: BodyID
    public var bodyType: BodyType
    public var geometry: ConvexShape
    public var transform: Transform
    public var isAwake: Bool
    public var isSensor: Bool
    public var userData: UInt64
}

/// Holds everything and moves it forward in time. Use from one thread at a time.
///
/// Reading guide: `step` (World+Step) is the table of contents; from there follow contacts
/// (World+Contacts), the solver (ContactSolver), sleeping (World+Sleep) and fast bodies
/// (World+Continuous). Everything lives in flat buffers of plain structs, addressed by index;
/// the public ids add a generation number that catches stale handles.
public final class World {
    public var gravity = Vec2(0, -9.81) {
        didSet {
            // A phone's tilt sensor jitters; only a real change should wake sleeping piles.
            if (gravity - wakeGravity).length > 0.1 { wakeGravity = gravity; wakeAll() }
        }
    }
    /// The gravity that last woke the bodies.
    var wakeGravity = Vec2(0, -9.81)
    /// More substeps make stacks and joints stiffer: twice as many, joints four times as stiff. 4 suits 60 Hz.
    public var substeps = 4
    /// Start each solve from the last step's impulses. Turn off to see how much it matters.
    public var warmStarting = true
    public var allowSleep = true { didSet { if !allowSleep && oldValue { wakeAll() } } }
    public var continuousCollision = true
    public var multithreaded = true
    /// Contacts slower than this do not bounce, m/s.
    public var restitutionThreshold: Float = 1
    public var hitSpeedThreshold: Float = 1

    public internal(set) var stats = StepStats()
    /// Events of the last step, in an order that is the same on every run. Touches that ended
    /// because you removed a body or shape are reported by the following step, with stale ids.
    public internal(set) var contactEvents: [ContactEvent] = []
    public internal(set) var brokenJoints: [JointID] = []
    public let fluid = ParticleFluid()
    /// Air, planets, and the forces of flight: drag, wings, thrusters. Off until used.
    public let flight = Flight()

    let bodies = Buffer<Body>()
    let shapes = Buffer<Shape>()
    let joints = Buffer<Joint>()
    /// First free slot in `joints`, linked through `nextA`, and the number of joints alive.
    var freeJoint: Int32 = K.nullIndex
    var jointCount = 0
    let broadPhase = BroadPhase()
    let contacts = ContactStore()
    let solver = ContactSolver()

    /// Indices of awake dynamic and kinematic bodies: all that a step needs to visit.
    let awakeBodies = Buffer<Int32>()
    /// Slots to reuse, last freed first.
    let freeBodies = Buffer<Int32>()
    let freeShapes = Buffer<Int32>()

    // Scratch space, kept between steps so that stepping does not allocate.
    let fastBodies = Buffer<Int32>()
    let islandRest = Buffer<Float>()
    let islandHead = Buffer<Int32>()
    let islandRoot = Buffer<Int32>()
    var pendingEvents: [ContactEvent] = []
    var isStepping = false

    public init() { flight.world = self }

    // MARK: Drawing

    public func forEachShape(_ body: (ShapeInfo) -> Void) {
        for i in 0..<shapes.count where shapes[i].isAlive {
            let s = shapes[i], b = bodies[s.body]
            body(ShapeInfo(id: shapeID(Int32(i)), body: bodyID(s.body), bodyType: b.type, geometry: s.geometry, transform: b.transform, isAwake: b.isAwake, isSensor: s.isSensor, userData: s.userData))
        }
    }
    public func forEachTreeBox(_ body: (_ box: AABB, _ depth: Int, _ isLeaf: Bool) -> Void) { broadPhase.forEachNode(body) }
}
