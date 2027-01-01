/// A rigid body, as the solver sees it. Trivial; lives in `World.bodies`.
struct Body {
    // What the contact solver reads in its inner loop comes first, to share a cache line.
    var linearVelocity: Vec2 = .zero
    var angularVelocity: Float = 0
    var invMass: Float = 0
    var invInertia: Float = 0
    /// Rotation since the start of the step, `q0`→`q`. Contacts use it to update separations.
    var deltaRotation: Rot = .identity
    /// Center motion since the start of the step; contacts and joints use it to update separations.
    var deltaPosition: Vec2 = .zero

    var q: Rot = .identity
    /// Center of mass, world.
    var center: Vec2 = .zero
    /// Rotation at the start of the step.
    var q0: Rot = .identity
    var center0: Vec2 = .zero

    var force: Vec2 = .zero
    var torque: Float = 0
    var mass: Float = 0
    var inertia: Float = 0
    /// Center of mass in the body's frame.
    var localCenter: Vec2 = .zero
    var linearDamping: Float = 0
    var angularDamping: Float = 0
    var gravityScale: Float = 1
    /// Seconds spent nearly still.
    var sleepTime: Float = 0

    var shapeHead: Int32 = K.nullIndex
    var jointHead: Int32 = K.nullIndex
    /// First contact link: contact << 1 | side, side 0 when this body is A.
    var contactHead: Int32 = K.nullIndex
    /// Awake: parent in the union-find forest that finds islands.
    /// Asleep: next body in the ring formed by the sleeping island.
    var island: Int32 = K.nullIndex
    /// Position in `World.awakeBodies`, or null when asleep or fixed.
    var awakeSlot: Int32 = K.nullIndex
    /// From the center of mass to the nearest and farthest surface: how far the body may move
    /// before it could skip through something, and how fast its rim moves when it spins.
    var minExtent: Float = 0
    var maxExtent: Float = 0
    var type: BodyType = .fixed
    var isAlive = false
    var isAwake = false
    var allowSleep = true
    var fixedRotation = false
    var isBullet = false
    var generation: UInt32 = 0
    var userData: UInt64 = 0
    /// Fuel on board, kg. Counts toward `mass` and `inertia`; thrusters use it up (`Flight/Thruster.swift`).
    var fuel: Float = 0
    /// Where the fuel sits, in the body's frame. Nil: spread evenly through the body.
    var fuelPoint: Vec2?

    /// Body origin and rotation: what shapes are placed with.
    @inline(__always) var transform: Transform { Transform(p: center - q.rotate(localCenter), q: q) }
    /// Awake and able to move (dynamic or kinematic), so the step has to look at it.
    @inline(__always) var isSimulated: Bool { isAwake && type != .fixed }
    /// Bound on the speed of any point of the body.
    @inline(__always) var topSpeed: Float { linearVelocity.length + abs(angularVelocity) * maxExtent }
    @inline(__always) func velocity(atOffset r: Vec2) -> Vec2 { linearVelocity + cross(angularVelocity, r) }
    /// `r` is the offset from the center of mass, in world orientation.
    @inline(__always) mutating func applyImpulse(_ p: Vec2, atOffset r: Vec2) {
        linearVelocity += invMass * p
        angularVelocity += invInertia * r.cross(p)
    }
}

/// A collision shape attached to a body. Trivial; lives in `World.shapes`.
struct Shape {
    var geometry = ConvexShape()
    var body: Int32 = K.nullIndex
    /// Next shape on the same body.
    var next: Int32 = K.nullIndex
    var proxy: Int32 = K.nullIndex
    /// Tight world box, as of the end of the last step.
    var aabb = AABB(lower: .zero, upper: .zero)
    /// The padded box held by the broad phase. While it contains `aabb` the tree needs no update.
    var paddedBox = AABB(lower: .zero, upper: .zero)
    var filter = Filter()
    var density: Float = 1
    var friction: Float = 0.6
    var restitution: Float = 0
    var isSensor = false
    var isAlive = false
    var generation: UInt32 = 0
    var userData: UInt64 = 0
}
