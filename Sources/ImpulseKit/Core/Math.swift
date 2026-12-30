// Units: meters, kilograms, seconds, radians. +y is up.

public typealias Vec2 = SIMD2<Float>

extension SIMD2 where Scalar == Float {
    @inlinable @inline(__always) public func dot(_ b: Vec2) -> Float { x * b.x + y * b.y }
    /// The z component of the 3D cross product.
    @inlinable @inline(__always) public func cross(_ b: Vec2) -> Float { x * b.y - y * b.x }
    /// `self × s`, with `s` along z. For a unit normal n, `n.cross(1)` is the right-hand tangent.
    @inlinable @inline(__always) public func cross(_ s: Float) -> Vec2 { Vec2(s * y, -s * x) }
    @inlinable @inline(__always) public var lengthSquared: Float { x * x + y * y }
    @inlinable @inline(__always) public var length: Float { (x * x + y * y).squareRoot() }
    /// Rotated 90° counterclockwise.
    @inlinable @inline(__always) public var leftPerp: Vec2 { Vec2(-y, x) }
    /// Rotated 90° clockwise.
    @inlinable @inline(__always) public var rightPerp: Vec2 { Vec2(y, -x) }
    /// Unit vector, or zero when too short to normalize.
    @inlinable @inline(__always) public var normalized: Vec2 {
        let l = length
        return l > 1e-9 ? self / l : .zero
    }
}

/// `w × r`, with `w` along z: the velocity at offset `r` on a body spinning at `w`.
@inlinable @inline(__always) public func cross(_ w: Float, _ r: Vec2) -> Vec2 { Vec2(-w * r.y, w * r.x) }

/// A rotation stored as cosine and sine.
public struct Rot: Equatable, Sendable {
    public var c: Float
    public var s: Float
    @inlinable @inline(__always) public init(c: Float, s: Float) { self.c = c; self.s = s }
    public init(_ angle: Float) { c = _cos(angle); s = _sin(angle) }
    public static let identity = Rot(c: 1, s: 0)
    public var angle: Float { _atan2(s, c) }
    @inlinable @inline(__always) public func rotate(_ v: Vec2) -> Vec2 { Vec2(c * v.x - s * v.y, s * v.x + c * v.y) }
    @inlinable @inline(__always) public func unrotate(_ v: Vec2) -> Vec2 { Vec2(c * v.x + s * v.y, -s * v.x + c * v.y) }
    /// First `other`, then self.
    @inlinable @inline(__always) public func times(_ o: Rot) -> Rot { Rot(c: c * o.c - s * o.s, s: s * o.c + c * o.s) }
    /// `self⁻¹ · o`: the rotation of `o` seen from self.
    @inlinable @inline(__always) public func inverseTimes(_ o: Rot) -> Rot { Rot(c: c * o.c + s * o.s, s: c * o.s - s * o.c) }
    /// Rotated by a small angle and renormalized.
    @inlinable @inline(__always) public func integrated(_ da: Float) -> Rot {
        let nc = c - da * s, ns = s + da * c
        let m = (nc * nc + ns * ns).squareRoot()
        let inv = m > 0 ? 1 / m : 0
        return Rot(c: nc * inv, s: ns * inv)
    }
}

/// Maps local points to world points: `q·v + p`.
public struct Transform: Equatable, Sendable {
    public var p: Vec2
    public var q: Rot
    @inlinable @inline(__always) public init(p: Vec2 = .zero, q: Rot = Rot(c: 1, s: 0)) { self.p = p; self.q = q }
    public static let identity = Transform()
    @inlinable @inline(__always) public func apply(_ v: Vec2) -> Vec2 { q.rotate(v) + p }
    @inlinable @inline(__always) public func unapply(_ v: Vec2) -> Vec2 { q.unrotate(v - p) }
}

public struct AABB: Equatable, Sendable {
    public var lower: Vec2
    public var upper: Vec2
    @inlinable @inline(__always) public init(lower: Vec2, upper: Vec2) { self.lower = lower; self.upper = upper }
    @inlinable @inline(__always) public var center: Vec2 { 0.5 * (lower + upper) }
    @inlinable @inline(__always) public var extents: Vec2 { 0.5 * (upper - lower) }
    @inlinable @inline(__always) public var perimeter: Float { let d = upper - lower; return 2 * (d.x + d.y) }
    @inlinable @inline(__always) public func overlaps(_ b: AABB) -> Bool {
        lower.x <= b.upper.x && lower.y <= b.upper.y && b.lower.x <= upper.x && b.lower.y <= upper.y
    }
    @inlinable @inline(__always) public func contains(_ b: AABB) -> Bool {
        lower.x <= b.lower.x && lower.y <= b.lower.y && b.upper.x <= upper.x && b.upper.y <= upper.y
    }
    @inlinable @inline(__always) public func contains(_ p: Vec2) -> Bool {
        lower.x <= p.x && lower.y <= p.y && p.x <= upper.x && p.y <= upper.y
    }
    @inlinable @inline(__always) public func union(_ b: AABB) -> AABB {
        AABB(lower: Vec2(min(lower.x, b.lower.x), min(lower.y, b.lower.y)),
             upper: Vec2(max(upper.x, b.upper.x), max(upper.y, b.upper.y)))
    }
    @inlinable @inline(__always) public func expanded(by m: Float) -> AABB { AABB(lower: lower - m, upper: upper + m) }
}
