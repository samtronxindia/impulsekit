/// A connection between two bodies. Anchors and axes are in each body's local frame.
///
/// Build one with the factory functions, change any field, then `world.addJoint(_:)`.
public struct JointDef: Sendable {
    public enum Kind: UInt8, Sendable {
        /// Keeps two anchors a length apart: a rod, or a spring when `springHertz > 0`. With limits
        /// and no spring, the length is free between the limits: a rope or a telescope.
        case distance
        /// Hinge.
        case revolute
        /// Slider along `localAxisA`.
        case prismatic
        /// Glue.
        case weld
        /// Slider with suspension along `localAxisA`, plus free spin with a motor.
        case wheel
        /// Pulls body B's anchor to `target`. For dragging with a finger. Body A is any fixed body.
        case mouse
    }
    public var kind: Kind
    public var bodyA: BodyID
    public var bodyB: BodyID
    public var localAnchorA: Vec2 = .zero
    public var localAnchorB: Vec2 = .zero
    /// Slide direction for prismatic and wheel.
    public var localAxisA: Vec2 = Vec2(1, 0)
    /// Angle of B relative to A that counts as zero (revolute, prismatic, weld).
    public var referenceAngle: Float = 0
    /// Rest length for distance joints.
    public var length: Float = 1

    /// 0 means rigid. Distance: along the rod. Revolute: angular, toward zero. Weld: linear and
    /// angular. Prismatic and wheel: along the axis, toward zero. Mouse: always a spring (0 means 5 Hz).
    /// The frequency is that of the two bodies' effective mass, so any mass gets the same feel.
    public var springHertz: Float = 0
    public var dampingRatio: Float = 0.7

    /// Meters (distance, prismatic, wheel) or radians (revolute).
    public var enableLimit = false
    public var lowerLimit: Float = 0
    public var upperLimit: Float = 0

    public var enableMotor = false
    /// Radians per second (revolute, wheel) or meters per second (prismatic).
    public var motorSpeed: Float = 0
    /// N·m (revolute, wheel) or N (prismatic).
    public var maxMotorForce: Float = 0

    /// Mouse joint: world target and strongest pull in newtons.
    public var target: Vec2 = .zero
    public var maxForce: Float = 0

    /// Whether the two bodies still collide with each other.
    public var collideConnected = false
    /// The joint breaks when its force passes this many newtons. Infinite never breaks.
    public var breakForce: Float = .infinity
    public var userData: UInt64 = 0

    public init(kind: Kind, bodyA: BodyID, bodyB: BodyID) { self.kind = kind; self.bodyA = bodyA; self.bodyB = bodyB }
}

/// Everything a joint's drawing or a readout needs.
public struct JointInfo: Sendable {
    public var kind: JointDef.Kind
    public var bodyA: BodyID
    public var bodyB: BodyID
    /// World positions.
    public var anchorA: Vec2
    public var anchorB: Vec2
    /// Newtons and newton-meters over the last step.
    public var force: Float
    /// Along a distance joint: positive when it is stretched (tension), negative when it is squeezed
    /// (compression). Zero for the other kinds.
    public var axialForce: Float
    public var torque: Float
    /// Current angle, translation or length, by kind.
    public var value: Float
    public var isSpring: Bool
}
