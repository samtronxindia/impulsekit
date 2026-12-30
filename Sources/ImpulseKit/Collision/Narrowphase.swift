// Contact generation between convex shapes.
//
// The method is the separating axis test, helped by one fact about convex polygons: whether they
// overlap or not, the edge that separates them best always holds a point of the closest pair. (Seen
// in the Minkowski difference B − A: the edge line farthest from the origin belongs to the edge
// nearest to it.) So one search over the edges finds both the overlap axis and, for polygons that
// are apart, the closest corners, and no separate distance algorithm such as GJK is needed.

/// Below this gap between the unrounded shapes, the direction between two corners is mostly rounding noise.
private let minCornerGap: Float = 1e-4
/// A nearly parallel pair of faces takes its normal from B only when B's is better by this much, so
/// that stacked boxes do not switch between two almost equal normals from step to step.
private let faceBias: Float = 0.1 * K.linearSlop

/// Contact points between two shapes, with the normal from A to B, all in world space.
///
/// Fills in `point`, `separation`, `id` and `normal`. Anchors, velocities and impulses are the
/// caller's. Points up to `speculativeDistance` apart are included, with positive separation.
func collide(_ a: ConvexShape, _ xfA: Transform, _ b: ConvexShape, _ xfB: Transform, speculativeDistance: Float) -> Manifold {
    if a.count > 1 && b.count > 1 {
        return collidePolygons(a, xfA, b, xfB, speculativeDistance)
    }
    if b.count == 1 {
        let c = xfA.q.unrotate(xfB.apply(b.point(0)) - xfA.p)
        return collideCircle(a, xfA, center: c, radius: b.radius, flip: false, speculativeDistance)
    }
    let c = xfB.q.unrotate(xfA.apply(a.point(0)) - xfB.p)
    return collideCircle(b, xfB, center: c, radius: a.radius, flip: true, speculativeDistance)
}

/// `center` is in the frame of `s`. There is only ever one point, so its id is always 0.
@inline(__always)
private func collideCircle(_ s: ConvexShape, _ xf: Transform, center: Vec2, radius: Float, flip: Bool, _ speculativeDistance: Float) -> Manifold {
    var m = Manifold()
    let (distance, n) = s.signedDistance(center)
    let separation = distance - radius
    guard separation <= speculativeDistance else { return m }
    m.normal = xf.q.rotate(flip ? -n : n)
    m.p0.point = xf.apply(center - (radius + 0.5 * separation) * n)
    m.p0.separation = separation
    m.count = 1
    return m
}

/// Points and edge normals of a shape, in the frame of shape A.
private struct Outline {
    var xs: SIMD8<Float>, ys: SIMD8<Float>, nxs: SIMD8<Float>, nys: SIMD8<Float>
    var radius: Float
    var count: Int
    @inline(__always) func point(_ i: Int) -> Vec2 { Vec2(xs[i], ys[i]) }
    @inline(__always) func normal(_ i: Int) -> Vec2 { Vec2(nxs[i], nys[i]) }
    @inline(__always) func next(_ i: Int) -> Int { i + 1 == count ? 0 : i + 1 }

    @inline(__always) init(_ s: ConvexShape) {
        xs = s.xs; ys = s.ys; nxs = s.nxs; nys = s.nys
        radius = s.radius; count = Int(s.count)
    }
    @inline(__always) init(_ s: ConvexShape, _ xf: Transform) {
        let c = xf.q.c, sn = xf.q.s
        xs = c * s.xs - sn * s.ys + xf.p.x
        ys = sn * s.xs + c * s.ys + xf.p.y
        nxs = c * s.nxs - sn * s.nys
        nys = sn * s.nxs + c * s.nys
        radius = s.radius; count = Int(s.count)
    }

    /// The edge that keeps `other` farthest out, and how far. All edges are tested at once, one point at a time.
    @inline(__always) func bestSeparatingEdge(from other: Outline) -> (edge: Int, separation: Float) {
        var nearest = SIMD8<Float>(repeating: .infinity)
        for j in 0..<other.count {
            let d = nxs * other.xs[j] + nys * other.ys[j]
            nearest.replace(with: d, where: d .< nearest)
        }
        nearest -= nxs * xs + nys * ys
        var edge = 0, best = nearest[0]
        for i in 1..<count where nearest[i] > best { best = nearest[i]; edge = i }
        return (edge, best)
    }

    /// The edge that faces `n` most squarely.
    @inline(__always) func edgeFacing(_ n: Vec2) -> Int {
        let d = nxs * n.x + nys * n.y
        var edge = 0, best = d[0]
        for i in 1..<count where d[i] < best { best = d[i]; edge = i }
        return edge
    }
}

/// Separating axis test, then clipping of the incident edge against the reference edge.
private func collidePolygons(_ shapeA: ConvexShape, _ xfA: Transform, _ shapeB: ConvexShape, _ xfB: Transform, _ speculativeDistance: Float) -> Manifold {
    var m = Manifold()
    // Working in A's frame keeps full precision far from the world's origin.
    let a = Outline(shapeA)
    let b = Outline(shapeB, Transform(p: xfA.q.unrotate(xfB.p - xfA.p), q: xfA.q.inverseTimes(xfB.q)))
    let reach = speculativeDistance + a.radius + b.radius

    let (edgeA, separationA) = a.bestSeparatingEdge(from: b)
    if separationA > reach { return m }
    let (edgeB, separationB) = b.bestSeparatingEdge(from: a)
    if separationB > reach { return m }

    let parallel = a.normal(edgeA).dot(b.normal(edgeB)) < -0.999
    let flip = separationB > separationA + (parallel ? faceBias : 0)
    let patch = flip
        ? clip(reference: b, edgeB, incident: a, separation: separationB)
        : clip(reference: a, edgeA, incident: b, separation: separationA)

    m.normal = xfA.q.rotate(flip ? -patch.normal : patch.normal)
    // An id names the two edges and which end of their shared stretch, whichever shape is the
    // reference and whichever corner limits the stretch. So impulses survive both kinds of change.
    let edges = flip ? patch.incidentEdge | edgeB << 3 : edgeA | patch.incidentEdge << 3
    let radii = a.radius + b.radius
    let toMiddle = 0.5 * (flip ? b.radius - a.radius : a.radius - b.radius)
    for end in 0..<2 {
        let (point, gap) = end == 0 ? patch.start : patch.end
        guard gap <= reach else { continue }
        var p = ManifoldPoint()
        p.point = xfA.apply(point + (toMiddle - 0.5 * gap) * patch.normal)
        p.separation = gap - radii
        p.id = UInt16(truncatingIfNeeded: edges | (flip ? 1 - end : end) << 6)
        if m.count == 0 { m.p0 = p } else { m.p1 = p }
        m.count += 1
    }
    return m
}

/// Where the incident edge lies over the reference edge: a point on the incident edge, and its gap to
/// the reference edge along `normal`, at each end of the stretch they share. An infinite gap means no point.
private struct Patch {
    var normal: Vec2
    var incidentEdge: Int
    var start: (point: Vec2, gap: Float) = (.zero, .infinity)
    var end: (point: Vec2, gap: Float) = (.zero, .infinity)
}

@inline(__always)
private func clip(reference r: Outline, _ edge: Int, incident s: Outline, separation: Float) -> Patch {
    let n = r.normal(edge), t = n.leftPerp
    let v1 = r.point(edge), v2 = r.point(r.next(edge))
    let length = t.dot(v2 - v1)

    // The incident edge runs against the reference edge, so its second point comes first along `t`.
    let other = s.edgeFacing(n)
    let w1 = s.point(s.next(other)), w2 = s.point(other)
    let u1 = t.dot(w1 - v1), u2 = t.dot(w2 - v1)
    let h1 = n.dot(w1 - v1), h2 = n.dot(w2 - v1)
    let lo = max(0, u1), hi = min(length, u2)
    var patch = Patch(normal: n, incidentEdge: other)

    if hi < lo {
        // Side by side: only the two nearest corners can touch. Two bare lines have no axis that
        // separates them end to end, so there the best separation says nothing.
        let atEnd = u1 > length
        let v = atEnd ? v2 : v1
        let d1 = w1 - v, d2 = w2 - v
        let useFirst = d1.lengthSquared < d2.lengthSquared
        let d = useFirst ? d1 : d2
        var hit = (point: useFirst ? w1 : w2, gap: useFirst ? h1 : h2)
        let distance = d.length
        if distance > minCornerGap && (separation > 0 || (r.count == 2 && s.count == 2)) {
            patch.normal = d / distance
            hit.gap = distance
        }
        if atEnd { patch.end = hit } else { patch.start = hit }
        return patch
    }
    if hi - lo < 1e-6 {
        // The incident edge stands upright on the reference edge.
        if h1 < h2 { patch.start = (w1, h1) } else { patch.end = (w2, h2) }
    } else {
        let f1 = (lo - u1) / (u2 - u1), f2 = (hi - u1) / (u2 - u1)
        patch.start = (w1 + f1 * (w2 - w1), h1 + f1 * (h2 - h1))
        patch.end = (w1 + f2 * (w2 - w1), h1 + f2 * (h2 - h1))
    }

    // When the lowest incident corner hangs past the end of the reference edge, two corners may be
    // the closest features. The true normal then points from corner to corner.
    guard separation > minCornerGap else { return patch }
    let firstLower = h1 < h2
    let w = firstLower ? w1 : w2, u = firstLower ? u1 : u2
    guard u < 0 || u > length else { return patch }
    let d = w - (u < 0 ? v1 : v2)
    guard d.dot((firstLower ? w2 : w1) - w) >= 0 else { return patch }
    let distance = d.length
    patch.normal = d / distance
    let c = n.dot(patch.normal)
    patch.start.gap *= c
    patch.end.gap *= c
    if u < 0 { patch.start = (w, distance) } else { patch.end = (w, distance) }
    return patch
}
