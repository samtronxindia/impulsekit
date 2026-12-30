/// Every collision shape is one thing: 1 to 8 points and a radius.
///
/// One point is a circle, two a capsule (or a line segment when the radius is zero), three or more
/// a convex polygon with optionally rounded corners. Points are counterclockwise, in the body's
/// local frame. Trivial on purpose, so shapes live in flat memory.
public struct ConvexShape: Sendable {
    public internal(set) var xs: SIMD8<Float> = .zero
    public internal(set) var ys: SIMD8<Float> = .zero
    /// Outward unit normal of the edge from point i to point i+1. For 2 points, both sides.
    public internal(set) var nxs: SIMD8<Float> = .zero
    public internal(set) var nys: SIMD8<Float> = .zero
    public internal(set) var centroid: Vec2 = .zero
    public internal(set) var radius: Float = 0
    public internal(set) var count: Int32 = 0

    public static let maxPoints = 8
    init() {}

    @inlinable @inline(__always) public func point(_ i: Int) -> Vec2 { Vec2(xs[i], ys[i]) }
    @inlinable @inline(__always) public func normal(_ i: Int) -> Vec2 { Vec2(nxs[i], nys[i]) }

    public static func circle(radius: Float, center: Vec2 = .zero) -> ConvexShape {
        var s = ConvexShape()
        s.count = 1; s.radius = radius; s.centroid = center
        s.xs[0] = center.x; s.ys[0] = center.y
        return s
    }
    public static func capsule(from a: Vec2, to b: Vec2, radius: Float) -> ConvexShape {
        if (b - a).length < K.linearSlop { return circle(radius: radius, center: 0.5 * (a + b)) }
        return fromCCW([a, b], radius: radius)
    }
    /// A line with no thickness. For static ground and walls.
    public static func segment(from a: Vec2, to b: Vec2) -> ConvexShape { capsule(from: a, to: b, radius: 0) }

    /// `cornerRadius` rounds the corners inward: the outer size stays `width` × `height`.
    public static func box(width: Float, height: Float, center: Vec2 = .zero, angle: Float = 0, cornerRadius r: Float = 0) -> ConvexShape {
        let h = Vec2(max(0.5 * width - r, K.linearSlop), max(0.5 * height - r, K.linearSlop))
        let xf = Transform(p: center, q: Rot(angle))
        return fromCCW([xf.apply(Vec2(-h.x, -h.y)), xf.apply(Vec2(h.x, -h.y)), xf.apply(h), xf.apply(Vec2(-h.x, h.y))], radius: r)
    }
    public static func regularPolygon(sides: Int, radius r: Float) -> ConvexShape {
        let n = max(3, min(sides, maxPoints))
        return fromCCW((0..<n).map { let a = 2 * Float.pi * Float($0) / Float(n) + .pi / 2; return Vec2(r * _cos(a), r * _sin(a)) }, radius: 0)
    }

    /// Points must already be convex and counterclockwise. Fills in normals and centroid.
    static func fromCCW(_ pts: [Vec2], radius: Float) -> ConvexShape {
        var s = ConvexShape()
        let n = pts.count
        s.count = Int32(n); s.radius = radius
        for i in 0..<n {
            s.xs[i] = pts[i].x; s.ys[i] = pts[i].y
            let nrm = (pts[(i + 1) % n] - pts[i]).rightPerp.normalized
            s.nxs[i] = nrm.x; s.nys[i] = nrm.y
        }
        if n < 3 {
            s.centroid = pts.reduce(.zero, +) / Float(n)
        } else {
            var c = Vec2.zero, area: Float = 0
            let o = pts[0]
            for i in 1..<(n - 1) {
                let a = pts[i] - o, b = pts[i + 1] - o
                let t = 0.5 * a.cross(b)
                area += t; c += t * (a + b) / 3
            }
            s.centroid = o + c / area
        }
        return s
    }

    /// Bounds in world space, radius included.
    @inline(__always) func aabb(_ xf: Transform) -> AABB {
        var lo = xf.apply(point(0)), hi = lo
        for i in 1..<max(1, Int(count)) {
            let v = xf.apply(point(i))
            lo = pointwiseMin(lo, v); hi = pointwiseMax(hi, v)
        }
        return AABB(lower: lo - radius, upper: hi + radius)
    }

    /// Distance from a local point to the surface (negative inside) and the outward direction there.
    @inline(__always) func signedDistance(_ p: Vec2) -> (distance: Float, normal: Vec2) {
        let n = Int(count)
        if n == 1 {
            let d = p - point(0), l = d.length
            return (l - radius, l > 1e-9 ? d / l : Vec2(0, 1))
        }
        // The edge whose line is farthest from `p` always holds the closest point; see Narrowphase.
        let s = nxs * (p.x - xs) + nys * (p.y - ys)
        var edge = 0, best = s[0]
        for i in 1..<n where s[i] > best { best = s[i]; edge = i }
        let nrm = normal(edge)
        if best > 0 || n == 2 {
            let a = p - point(edge), b = p - point(edge + 1 == n ? 0 : edge + 1), t = nrm.leftPerp
            let beforeStart = a.dot(t) < 0
            if beforeStart || b.dot(t) > 0 {
                let d = beforeStart ? a : b, l = d.length
                return (l - radius, l > 1e-9 ? d / l : nrm)
            }
        }
        return (best - radius, nrm)
    }
}
