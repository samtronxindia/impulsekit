/// Handles stay safe after deletion: a stale one no longer matches its slot's generation.
/// Codable, so that a game can save them next to a `WorldSnapshot`.
public struct BodyID: Hashable, Codable, Sendable { let index: Int32; let generation: UInt32 }
public struct ShapeID: Hashable, Codable, Sendable { let index: Int32; let generation: UInt32 }
public struct JointID: Hashable, Codable, Sendable { let index: Int32; let generation: UInt32 }

public enum BodyType: UInt8, Sendable {
    /// Never moves; infinite mass.
    case fixed
    /// Moves at the velocity you set; pushes others, is never pushed.
    case kinematic
    case dynamic
}

public struct BodyDef: Sendable {
    public var type: BodyType = .dynamic
    /// World position of the body's origin.
    public var position: Vec2 = .zero
    public var angle: Float = 0
    public var linearVelocity: Vec2 = .zero
    public var angularVelocity: Float = 0
    public var linearDamping: Float = 0
    public var angularDamping: Float = 0
    public var gravityScale: Float = 1
    public var fixedRotation = false
    public var allowSleep = true
    /// Swept collision against other moving bodies too (against fixed ones it is always on).
    public var isBullet = false
    public var userData: UInt64 = 0
    public init(type: BodyType = .dynamic, position: Vec2 = .zero, angle: Float = 0) {
        self.type = type; self.position = position; self.angle = angle
    }
}

/// Two shapes collide when each one's `category` is in the other's `mask`.
public struct Filter: Sendable {
    public var category: UInt32 = 1
    public var mask: UInt32 = .max
    /// Equal nonzero groups override the masks: positive always collides, negative never.
    public var group: Int32 = 0
    public init(category: UInt32 = 1, mask: UInt32 = .max, group: Int32 = 0) {
        self.category = category; self.mask = mask; self.group = group
    }
    @inline(__always) func collides(with o: Filter) -> Bool {
        if group != 0 && group == o.group { return group > 0 }
        return category & o.mask != 0 && o.category & mask != 0
    }
}

public struct ShapeDef: Sendable {
    /// kg/m². Sensors add no mass.
    public var density: Float = 1
    public var friction: Float = 0.6
    /// Bounciness, 0...1.
    public var restitution: Float = 0
    /// Detects overlap but does not push.
    public var isSensor = false
    public var filter = Filter()
    public var userData: UInt64 = 0
    public init(density: Float = 1, friction: Float = 0.6, restitution: Float = 0) {
        self.density = density; self.friction = friction; self.restitution = restitution
    }
}

enum K {
    /// Too small to see: gaps and overlaps below this count as touching.
    static let linearSlop: Float = 0.005
    /// Contacts are created this far before touching, which stops most tunneling.
    static let speculativeDistance: Float = 0.02
    /// How much broadphase boxes are padded, so that small motions need no tree update.
    static let aabbMargin: Float = 0.1
    /// Fastest that contacts push overlapping bodies apart, m/s. Keeps deep overlaps from exploding.
    static let maxPushOutSpeed: Float = 3
    /// Limits that only broken scenes reach; they keep numbers finite.
    static let maxSpeed: Float = 1000
    static let maxRotationPerSubstep: Float = 0.25 * .pi
    /// An island sleeps once all its bodies have been slower than this (m/s) for `timeToSleep` seconds.
    static let sleepSpeed: Float = 0.05
    static let timeToSleep: Float = 0.5
    static let nullIndex: Int32 = -1
}
