/// Solver state of one joint. Trivial; lives in `World.joints`.
///
/// One flat layout serves all six kinds: a joint is a mix of the same few constraints (a pinned
/// point, a locked angle, and one free direction with spring, motor and limits), so most
/// fields are shared and the solver needs no per-kind storage.
struct Joint {
    // MARK: Set up by `addJoint`
    var kind: JointDef.Kind = .distance
    var isAlive = false
    var collideConnected = false
    var enableLimit = false
    var enableMotor = false
    /// Rebuilt by `prepare`: at least one body can be moved by the solver.
    var isActive = false
    var bodyA: Int32 = K.nullIndex
    var bodyB: Int32 = K.nullIndex
    /// Next joints in each body's list. Link (joint << 1 | side), side 0 for A and 1 for B.
    /// `nextA` also links the list of free slots.
    var nextA: Int32 = K.nullIndex
    var nextB: Int32 = K.nullIndex

    var localAnchorA: Vec2 = .zero
    var localAnchorB: Vec2 = .zero
    var localAxisA = Vec2(1, 0)
    /// World target of a mouse joint.
    var target: Vec2 = .zero
    var referenceAngle: Float = 0
    /// Rest length (distance only; zero for the other kinds).
    var length: Float = 0
    var springHertz: Float = 0
    var dampingRatio: Float = 0
    var lowerLimit: Float = 0
    var upperLimit: Float = 0
    var motorSpeed: Float = 0
    var maxMotorForce: Float = 0
    var maxForce: Float = 0
    var breakForce: Float = .infinity

    // MARK: Set up by `prepare` each step
    var invMassA: Float = 0
    var invInertiaA: Float = 0
    var invMassB: Float = 0
    var invInertiaB: Float = 0
    /// Anchors from the centers of mass, in body axes.
    var offsetA: Vec2 = .zero
    var offsetB: Vec2 = .zero
    /// Center of B minus center of A at the start of the step. Adding small motions to this
    /// keeps precision far from the world's origin.
    var centerDelta: Vec2 = .zero
    var spring = Gains.rigid
    /// Substep length the impulses belong to.
    var h: Float = 0

    // MARK: Accumulated impulses, kept between steps for warm starting
    /// Revolute, weld, mouse: the point constraint. Distance (rigid), prismatic, wheel: x only.
    var linearImpulse: Vec2 = .zero
    /// The locked angle.
    var angularImpulse: Float = 0
    /// The free direction.
    var springImpulse: Float = 0
    var motorImpulse: Float = 0
    var lowerImpulse: Float = 0
    var upperImpulse: Float = 0
    /// Largest linear impulse of any substep of this step, for `breakForce`.
    var peakImpulse: Float = 0

    // MARK: Position errors measured in the main solve and kept for the relax pass
    var linearError: Vec2 = .zero
    var angularError: Float = 0
    var springError: Float = 0

    /// Angle of B relative to A less the reference. Counts full turns for revolute joints.
    var angle: Float = 0
    /// Last good direction of a distance joint, for when its anchors coincide.
    var axis = Vec2(1, 0)

    var generation: UInt32 = 0
    var userData: UInt64 = 0
}

extension Joint {
    /// Along the free direction: spring, motor and limits together.
    @inline(__always) var freeImpulse: Float { springImpulse + motorImpulse + lowerImpulse - upperImpulse }

    /// Size of the whole impulse the joint passes between its bodies in one substep.
    var totalImpulse: (linear: Float, angular: Float) {
        switch kind {
        case .distance: return (abs(linearImpulse.x + freeImpulse), 0)
        case .revolute: return (linearImpulse.length, abs(freeImpulse))
        case .prismatic: return (Vec2(linearImpulse.x, freeImpulse).length, abs(angularImpulse))
        // The wheel's motor turns it, so it is not part of the push along the axis.
        case .wheel: return (Vec2(linearImpulse.x, freeImpulse - motorImpulse).length, abs(motorImpulse))
        case .weld, .mouse: return (linearImpulse.length, abs(angularImpulse))
        }
    }

    /// Follows B's angle relative to A. The raw angle repeats every turn; of the possible values
    /// this takes the one nearest `previous`.
    @inline(__always) func relativeAngle(_ qA: Rot, _ qB: Rot, near previous: Float) -> Float {
        let raw = fastAngle(qA.inverseTimes(qB)) - referenceAngle
        return raw + 2 * .pi * ((previous - raw) / (2 * .pi)).rounded()
    }

    mutating func clearImpulses() {
        linearImpulse = .zero; angularImpulse = 0
        springImpulse = 0; motorImpulse = 0; lowerImpulse = 0; upperImpulse = 0
    }
    mutating func scaleImpulses(_ s: Float) {
        linearImpulse *= s; angularImpulse *= s
        springImpulse *= s; motorImpulse *= s; lowerImpulse *= s; upperImpulse *= s
    }
}

/// Angle of a rotation within 3e-6 rad, several times faster than `atan2f`: a minimax
/// polynomial for atan on 0...1, extended to the full circle by symmetry.
@inline(__always) func fastAngle(_ q: Rot) -> Float {
    let c = abs(q.c), s = abs(q.s)
    let hi = max(c, s)
    guard hi > 0 else { return 0 }
    let t = min(c, s) / hi, u = t * t
    var a = t + t * u * (-0.33296597 + u * (0.19518287 + u * (-0.11981888 + u * (0.05580615 - 0.012808368 * u))))
    if s > c { a = 0.5 * .pi - a }
    if q.c < 0 { a = .pi - a }
    return q.s < 0 ? -a : a
}
