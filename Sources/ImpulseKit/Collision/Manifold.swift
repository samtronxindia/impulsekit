/// One point where two shapes touch, with the state the solver keeps between steps.
public struct ManifoldPoint: Sendable {
    /// World position, midway between the surfaces.
    public internal(set) var point: Vec2 = .zero
    /// Gap along the normal; negative when overlapping.
    public internal(set) var separation: Float = 0
    /// Offsets from each body's center of mass, in world orientation, at the start of the step.
    var anchorA: Vec2 = .zero
    var anchorB: Vec2 = .zero
    /// Impulses in N·s per substep, kept from step to step for warm starting.
    public internal(set) var normalImpulse: Float = 0
    public internal(set) var tangentImpulse: Float = 0
    /// Largest normal impulse in any substep of the last step.
    public internal(set) var maxNormalImpulse: Float = 0
    /// Approach speed before solving, for restitution.
    var normalVelocity: Float = 0
    /// Which features touch. The same feature keeps its id from step to step.
    var id: UInt16 = 0
    var persisted = false
}

public struct Manifold: Sendable {
    /// Unit, from shape A to shape B, in world space.
    public internal(set) var normal: Vec2 = .zero
    public internal(set) var count: Int32 = 0
    public internal(set) var p0 = ManifoldPoint()
    public internal(set) var p1 = ManifoldPoint()
    init() {}
    public subscript(i: Int) -> ManifoldPoint {
        @inline(__always) get { i == 0 ? p0 : p1 }
        @inline(__always) _modify { if i == 0 { yield &p0 } else { yield &p1 } }
    }
}
