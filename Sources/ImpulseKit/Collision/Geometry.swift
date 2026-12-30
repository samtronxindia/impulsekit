struct MassData {
    var mass: Float
    var center: Vec2
    /// About the center of mass.
    var inertia: Float
}

extension ConvexShape {
    /// Mass, center and inertia of the shape filled at `density` (kg/m²), rounded parts included.
    ///
    /// Exact: the shape is split into the polygon's triangles, one rectangle of width `radius` along
    /// each edge, and one circular sector around each corner. A line has no area, so no mass.
    func massData(density: Float) -> MassData {
        let n = Int(count), r = radius, o = centroid
        // Area and its first and second moments, about `o`.
        var area: Float = 0, first = Vec2.zero, second: Float = 0
        for i in 0..<n {
            let a = point(i) - o, b = point(i + 1 == n ? 0 : i + 1) - o
            if n > 2 {
                let c = a.cross(b)
                area += 0.5 * c
                first += c * (a + b) / 6
                second += c * (a.dot(a) + a.dot(b) + b.dot(b)) / 12
            }
            guard r > 0 else { continue }
            if n > 1 {
                let l = (b - a).length, strip = l * r, c = 0.5 * (a + b) + 0.5 * r * normal(i)
                area += strip
                first += strip * c
                second += strip * (c.dot(c) + (l * l + r * r) / 12)
            }
            // The sector sweeps from the previous edge's normal to this one's: all the way around for a circle.
            let from = normal(i == 0 ? n - 1 : i - 1), to = normal(i)
            let angle = n == 1 ? 2 * Float.pi : abs(_atan2(from.cross(to), from.dot(to)))
            let sector = 0.5 * angle * r * r
            let moment = (r * r * r / 3) * (to - from).rightPerp
            area += sector
            first += sector * a + moment
            second += sector * a.dot(a) + 2 * a.dot(moment) + 0.5 * sector * r * r
        }
        guard area > 0 else { return MassData(mass: 0, center: centroid, inertia: 0) }
        let c = first / area
        return MassData(mass: density * area, center: o + c, inertia: density * max(0, second - area * c.dot(c)))
    }

    /// The convex hull of any points, reduced to at most 8. Nil when they are nearly on one line.
    ///
    /// Extra corners are dropped in the order that loses the least area, so the result stays inside
    /// the true hull. Corners that stick out less than half of `linearSlop` are dropped too.
    public static func polygon(_ points: [Vec2], radius: Float = 0) -> ConvexShape? {
        let sorted = points.filter { $0.x.isFinite && $0.y.isFinite }
            .sorted { $0.x != $1.x ? $0.x < $1.x : $0.y < $1.y }
        guard sorted.count >= 3 else { return nil }

        // Andrew's monotone chain: the lower side from left to right, then the upper side back.
        var hull: [Vec2] = []
        func extend(_ p: Vec2, downTo first: Int) {
            while hull.count > first, (hull[hull.count - 1] - hull[hull.count - 2]).cross(p - hull[hull.count - 2]) <= 0 { hull.removeLast() }
            hull.append(p)
        }
        for p in sorted { extend(p, downTo: 1) }
        let lower = hull.count
        for p in sorted.dropLast().reversed() { extend(p, downTo: lower) }
        hull.removeLast()

        /// Smallest value over all corners, given each corner and its neighbors.
        func smallest(_ measure: (_ before: Vec2, _ corner: Vec2, _ after: Vec2) -> Float) -> (index: Int, value: Float) {
            let n = hull.count
            var best = (index: 0, value: Float.infinity)
            for i in 0..<n {
                let v = measure(hull[(i + n - 1) % n], hull[i], hull[(i + 1) % n])
                if v < best.value { best = (i, v) }
            }
            return best
        }
        guard hull.count >= 3 else { return nil }
        while hull.count > maxPoints {
            hull.remove(at: smallest { ($1 - $0).cross($2 - $0) }.index)
        }
        while true {
            // Height of the corner over the line through its neighbors. Also small for near-duplicates.
            let flattest = smallest { ($1 - $0).cross(($2 - $0).normalized) }
            if flattest.value > 0.5 * K.linearSlop { break }
            if hull.count == 3 { return nil }
            hull.remove(at: flattest.index)
        }
        return fromCCW(hull, radius: max(0, radius))
    }
}

public struct RayHit: Sendable {
    public internal(set) var shape: ShapeID
    public internal(set) var point: Vec2
    public internal(set) var normal: Vec2
    /// 0 at the ray's start, 1 at its end.
    public internal(set) var fraction: Float
}

extension ConvexShape {
    /// Local-space ray against the shape. Nil on a miss or when starting inside.
    ///
    /// A line has two sides but no thickness: a ray that runs along it misses.
    func rayCast(from a: Vec2, to b: Vec2) -> (fraction: Float, normal: Vec2)? {
        let n = Int(count), length = (b - a).length
        guard length > 1e-9, signedDistance(a).distance > 0 else { return nil }
        let dir = (b - a) / length
        var best = length, normal = Vec2.zero

        if n >= 3 && radius == 0 {
            // Cyrus–Beck: the ray enters the polygon where it crosses the last of the lines it faces.
            var enter: Float = 0, exit = length
            for i in 0..<n {
                let nrm = self.normal(i), height = nrm.dot(a - point(i)), speed = nrm.dot(dir)
                if speed < 0 {
                    let t = -height / speed
                    if t > enter { enter = t; normal = nrm }
                } else if speed > 0 {
                    exit = min(exit, -height / speed)
                } else if height > 0 { return nil }
            }
            return enter <= exit && normal != .zero ? (min(1, enter / length), normal) : nil
        }

        // The outline of a rounded shape is made of edges moved out by the radius and circles at the corners.
        for i in 0..<n {
            if n > 1 {
                let nrm = self.normal(i), speed = nrm.dot(dir)
                if speed < 0 {
                    let v = point(i), w = point(i + 1 == n ? 0 : i + 1)
                    let t = (radius - nrm.dot(a - v)) / speed
                    let along = nrm.leftPerp.dot(a + t * dir - v)
                    if t >= 0 && t <= best && along >= 0 && along <= (w - v).length { best = t; normal = nrm }
                }
            }
            if radius > 0 {
                // Measured from the ray's closest approach to the center, which stays precise for long rays.
                let toCenter = point(i) - a, nearest = toCenter.dot(dir)
                let miss = toCenter - nearest * dir
                let half2 = radius * radius - miss.lengthSquared
                if half2 >= 0 {
                    let t = nearest - half2.squareRoot()
                    if t >= 0 && t <= best { best = t; normal = (t * dir - toCenter).normalized }
                }
            }
        }
        return normal != .zero ? (best / length, normal) : nil
    }
}

/// A body's motion over one step: start and end of the center of mass, start and end rotation.
struct Sweep {
    var c0: Vec2
    var c1: Vec2
    var q0: Rot
    var q1: Rot
    var localCenter: Vec2

    /// Angle turned over the sweep, the short way around.
    @inline(__always) var turn: Float { q0.inverseTimes(q1).angle }
    @inline(__always) func transform(at t: Float, turn: Float) -> Transform {
        let q = q0.times(Rot(t * turn))
        return Transform(p: c0 + t * (c1 - c0) - q.rotate(localCenter), q: q)
    }
}

/// First time in 0...1 when two moving shapes come within `K.linearSlop` of touching; 1 if never.
/// `sweepA/B` give start and end transforms of the center of mass plus the local center.
///
/// Shapes that already start that close, or overlap, also give 1: they have a contact, and the
/// discrete solver handles it. Stopping them here would make sliding bodies stick.
///
/// Conservative advancement: no point can approach faster than the bodies' relative speed along the
/// normal plus spin times size, so it is safe to move ahead by gap ÷ that speed, and repeat. The
/// result can be early, when the iteration limit cuts it off, but never late.
///
/// With `allowedOverlap` it finds instead when they overlap by that much.
func timeOfImpact(_ a: ConvexShape, _ sweepA: Sweep, _ b: ConvexShape, _ sweepB: Sweep, allowedOverlap: Float = 0) -> Float {
    let target = allowedOverlap > 0 ? -allowedOverlap : K.linearSlop, tolerance = 0.1 * K.linearSlop
    let turnA = sweepA.turn, turnB = sweepB.turn
    let spin = abs(turnA) * a.reach(from: sweepA.localCenter) + abs(turnB) * b.reach(from: sweepB.localCenter)
    let motion = (sweepA.c1 - sweepA.c0) - (sweepB.c1 - sweepB.c0)
    var t: Float = 0
    for i in 0..<32 {
        let m = collide(a, sweepA.transform(at: t, turn: turnA), b, sweepB.transform(at: t, turn: turnB), speculativeDistance: .infinity)
        let gap = m.count > 1 ? min(m.p0.separation, m.p1.separation) : m.p0.separation
        if gap <= target + tolerance { return i == 0 ? 1 : t }
        let speed = motion.dot(m.normal) + spin
        guard speed > 0 else { return 1 }
        t += (gap - target) / speed
        if !(t < 1) { return 1 }
    }
    return t
}

extension ConvexShape {
    /// Largest distance from `p` to a point of the shape, radius left out (it does not change with rotation).
    @inline(__always) fileprivate func reach(from p: Vec2) -> Float {
        var r2: Float = 0
        for i in 0..<Int(count) { r2 = max(r2, (point(i) - p).lengthSquared) }
        return r2.squareRoot()
    }
}
