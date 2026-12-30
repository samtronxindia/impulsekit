import Testing
@testable import ImpulseKit

/// xorshift, so that failures repeat.
private struct Random {
    var state: UInt64
    init(_ seed: UInt64) { state = 0x9E37_79B9_7F4A_7C15 ^ (seed &* 0xBF58_476D_1CE4_E5B9) }
    mutating func float(_ lo: Float, _ hi: Float) -> Float {
        state ^= state << 13; state ^= state >> 7; state ^= state << 17
        return lo + (hi - lo) * Float(state % 1_000_003) / 1_000_003
    }
    mutating func vec(_ r: Float) -> Vec2 { Vec2(float(-r, r), float(-r, r)) }
    mutating func shape() -> ConvexShape {
        let r = float(0, 1) < 0.4 ? 0 : float(0.02, 0.3)
        switch Int(float(0, 4.99)) {
        case 0: return .circle(radius: float(0.1, 0.6), center: vec(0.3))
        case 1: return .capsule(from: vec(1), to: vec(1), radius: r)
        case 2: return .box(width: float(0.5, 2), height: float(0.5, 2), angle: float(0, 3), cornerRadius: 0.5 * r)
        case 3: return .regularPolygon(sides: Int(float(3, 8.99)), radius: float(0.3, 1))
        default: return .polygon((0..<Int(float(3, 14))).map { _ in vec(1) }, radius: r) ?? shape()
        }
    }
}

private func gap(_ m: Manifold) -> Float { m.count == 2 ? min(m.p0.separation, m.p1.separation) : m.p0.separation }

struct MassTests {
    private func check(_ m: MassData, mass: Float, inertia: Float, center: Vec2 = .zero) {
        #expect(abs(m.mass - mass) < 1e-4 * mass)
        #expect(abs(m.inertia - inertia) < 2e-4 * inertia)
        #expect((m.center - center).length < 1e-4)
    }
    @Test func circleBoxAndCapsule() {
        check(ConvexShape.circle(radius: 0.5, center: Vec2(3, 4)).massData(density: 2),
              mass: 2 * .pi * 0.25, inertia: 2 * .pi * 0.25 * 0.125, center: Vec2(3, 4))
        check(ConvexShape.box(width: 2, height: 1, center: Vec2(1, -2), angle: 0.7).massData(density: 3),
              mass: 6, inertia: 6 * 5 / 12, center: Vec2(1, -2))
        // A rectangle l × 2r and two half discs whose centroids lie 4r/3π beyond its ends.
        let r: Float = 0.3, l: Float = 1.4, rect = 2 * r * l, disc = Float.pi * r * r, e = 4 * r / (3 * .pi)
        let caps = disc * (0.5 * r * r - e * e + (0.5 * l + e) * (0.5 * l + e))
        check(ConvexShape.capsule(from: Vec2(-0.7, 0), to: Vec2(0.7, 0), radius: r).massData(density: 1),
              mass: rect + disc, inertia: rect * (l * l + 4 * r * r) / 12 + caps)
    }
    @Test func roundedBox() {
        // Inner square, four strips, and four quarter discs that together make one disc.
        let s: Float = 0.8, r: Float = 0.1, q = Float.pi * r * r / 4, e = 4 * r / (3 * .pi)
        let strip = 4 * (s * r) * ((s * s + r * r) / 12 + (0.5 * s + 0.5 * r) * (0.5 * s + 0.5 * r))
        let corner = 4 * q * (0.5 * r * r - 2 * e * e + 2 * (0.5 * s + e) * (0.5 * s + e))
        check(ConvexShape.box(width: 1, height: 1, cornerRadius: r).massData(density: 1),
              mass: s * s + 4 * s * r + 4 * q, inertia: s * s * s * s / 6 + strip + corner)
    }
    @Test func matchesSamplingWhenAsymmetric() {
        let s = ConvexShape.polygon([Vec2(0, 0), Vec2(2, 0.2), Vec2(0.3, 1)], radius: 0.25)!
        var n: Float = 0, c = Vec2.zero, second: Float = 0
        let h: Float = 0.01
        for i in -40..<240 { for j in -40..<140 {
            let p = h * Vec2(Float(i) + 0.5, Float(j) + 0.5)
            if s.signedDistance(p).distance < 0 { n += 1; c += p; second += p.lengthSquared }
        } }
        c /= n
        let m = s.massData(density: 1)
        #expect(abs(m.mass - n * h * h) < 0.005 * m.mass)
        #expect((m.center - c).length < 0.002)
        #expect(abs(m.inertia - h * h * (second - n * c.lengthSquared)) < 0.01 * m.inertia)
    }
    @Test func lineHasNoMass() {
        let m = ConvexShape.segment(from: Vec2(0, 0), to: Vec2(2, 0)).massData(density: 5)
        #expect(m.mass == 0 && m.inertia == 0 && m.center == Vec2(1, 0))
    }
}

struct HullTests {
    @Test func dropsInnerDuplicateAndCollinearPoints() {
        let square = [Vec2(0, 0), Vec2(1, 0), Vec2(1, 1), Vec2(0, 1)]
        let s = ConvexShape.polygon([Vec2(0.5, 0), Vec2(0.5, 0.5), Vec2(1, 0.4), Vec2(1.0001, 1.0001)] + square.reversed() + square)!
        #expect(s.count == 4)
        #expect((s.centroid - Vec2(0.5, 0.5)).length < 1e-3)
        #expect(abs(s.massData(density: 1).mass - 1) < 1e-3)
    }
    @Test func reducesToEightAndKeepsTheArea() {
        let circle = (0..<200).map { Rot(Float($0) * 0.0314159).rotate(Vec2(1, 0)) }
        let s = ConvexShape.polygon(circle)!
        #expect(s.count == 8)
        // A regular octagon has 2.83 of the circle's 3.14.
        #expect(s.massData(density: 1).mass > 2.6)
    }
    @Test func degenerateIsNil() {
        #expect(ConvexShape.polygon([]) == nil)
        #expect(ConvexShape.polygon([Vec2(1, 1), Vec2(1, 1), Vec2(1, 1)]) == nil)
        #expect(ConvexShape.polygon((0..<10).map { Vec2(Float($0), 0.5 * Float($0)) }) == nil)
        #expect(ConvexShape.polygon([Vec2(0, 0), Vec2(1, 0), Vec2(.nan, 1)]) == nil)
    }
    @Test func alwaysConvexAndCounterclockwise() {
        var rng = Random(1)
        for _ in 0..<300 {
            let points = (0..<20).map { _ in rng.vec(1) }
            let s = ConvexShape.polygon(points)!
            for i in 0..<Int(s.count) { for j in 0..<Int(s.count) {
                #expect(s.normal(i).dot(s.point(j) - s.point(i)) < 1e-5)
            } }
        }
    }
}

struct NarrowphaseTests {
    /// Best separation over all directions, by sampling and ternary search: minus the penetration
    /// depth when the points' hulls overlap, their distance when they do not.
    private func bruteForce(_ a: [Vec2], _ b: [Vec2]) -> Float {
        func separation(_ angle: Float) -> Float {
            let u = Rot(angle).rotate(Vec2(1, 0))
            var hi = -Float.infinity, lo = Float.infinity
            for p in a { hi = max(hi, p.dot(u)) }
            for p in b { lo = min(lo, p.dot(u)) }
            return lo - hi
        }
        let n = 180, step = 2 * Float.pi / Float(n)
        var best = -Float.infinity, at: Float = 0
        for i in 0..<n {
            let s = separation(Float(i) * step)
            if s > best { best = s; at = Float(i) * step }
        }
        var lo = at - 2 * step, hi = at + 2 * step
        for _ in 0..<25 {
            let x = lo + (hi - lo) / 3, y = hi - (hi - lo) / 3
            if separation(x) < separation(y) { lo = x } else { hi = y }
        }
        return max(best, separation(0.5 * (lo + hi)))
    }

    @Test func matchesBruteForce() {
        var rng = Random(2)
        for _ in 0..<1500 {
            let a = rng.shape(), b = rng.shape()
            let xa = Transform(p: rng.vec(1), q: Rot(rng.float(-3, 3)))
            let nearlyAligned = rng.float(0, 1) < 0.2
            let xb = Transform(p: xa.p + rng.vec(2), q: nearlyAligned ? xa.q.times(Rot(rng.float(-0.01, 0.01))) : Rot(rng.float(-3, 3)))
            let pa = (0..<Int(a.count)).map { xa.apply(a.point($0)) }, pb = (0..<Int(b.count)).map { xb.apply(b.point($0)) }
            let m = collide(a, xa, b, xb, speculativeDistance: .infinity)
            #expect(m.count > 0 && abs(m.normal.length - 1) < 1e-5)
            #expect(m.count < 2 || m.p0.id != m.p1.id)

            // Sampling can only miss the best axis, and the face bias may give up half a millimeter.
            let radii = a.radius + b.radius
            #expect(gap(m) > bruteForce(pa, pb) - radii - 6e-4)
            // The normal really separates the shapes by the gap it reports.
            let along = pb.map { $0.dot(m.normal) }.min()! - pa.map { $0.dot(m.normal) }.max()! - radii
            #expect(abs(along - gap(m)) < 6e-4)
            // The closest contact point lies midway between the surfaces.
            if gap(m) > 0 {
                let p = m.count == 2 && m.p1.separation < m.p0.separation ? m.p1 : m.p0
                #expect(abs(a.signedDistance(xa.unapply(p.point)).distance - 0.5 * p.separation) < 1.5e-3)
                #expect(abs(b.signedDistance(xb.unapply(p.point)).distance - 0.5 * p.separation) < 1.5e-3)
            }
        }
    }

    @Test func boxOnBox() {
        let b = ConvexShape.box(width: 1, height: 1)
        let m = collide(b, .identity, b, Transform(p: Vec2(0.25, 0.99)), speculativeDistance: 0.02)
        #expect(m.count == 2)
        #expect((m.normal - Vec2(0, 1)).length < 1e-6)
        let xs = [m.p0.point.x, m.p1.point.x].sorted()
        #expect(abs(xs[0] + 0.25) < 1e-5 && abs(xs[1] - 0.5) < 1e-5)
        #expect(abs(m.p0.separation + 0.01) < 1e-5 && abs(m.p0.point.y - 0.495) < 1e-5)
    }

    /// The solver's stored impulses follow the ids, so jitter must not change them.
    @Test func idsAndNormalSurviveJitter() {
        var rng = Random(3)
        for corner in [Float(0), 0.05] {
            let b = ConvexShape.box(width: 1, height: 1, cornerRadius: corner)
            let first = collide(b, .identity, b, Transform(p: Vec2(0, 0.995)), speculativeDistance: 0.02)
            for _ in 0..<500 {
                let xa = Transform(p: rng.vec(1e-3), q: Rot(rng.float(-1e-3, 1e-3)))
                let xb = Transform(p: Vec2(0, 0.997) + rng.vec(2e-3), q: Rot(rng.float(-1e-3, 1e-3)))
                let m = collide(b, xa, b, xb, speculativeDistance: 0.02)
                #expect(m.count == 2)
                #expect((m.normal - Vec2(0, 1)).length < 5e-3)
                #expect(Set([m.p0.id, m.p1.id]) == Set([first.p0.id, first.p1.id]))
                let left = m.p0.point.x < 0 ? m.p0.id : m.p1.id
                #expect(left == (first.p0.point.x < 0 ? first.p0.id : first.p1.id))
            }
        }
    }

    @Test func roundedCornersMeetAlongTheDiagonal() {
        let b = ConvexShape.box(width: 1, height: 1, cornerRadius: 0.1)
        let m = collide(b, .identity, b, Transform(p: Vec2(0.95, 0.95)), speculativeDistance: 0.02)
        #expect(m.count == 1)
        #expect((m.normal - Vec2(1, 1).normalized).length < 1e-4)
        #expect(abs(m.p0.separation - (0.15 * Float(2).squareRoot() - 0.2)) < 1e-5)
    }

    @Test func linesEndToEnd() {
        let s = ConvexShape.segment(from: Vec2(0, 0), to: Vec2(1, 0))
        let m = collide(s, .identity, s, Transform(p: Vec2(1.5, 0)), speculativeDistance: .infinity)
        #expect(abs(gap(m) - 0.5) < 1e-6 && (m.normal - Vec2(1, 0)).length < 1e-6)
        #expect(collide(s, .identity, s, Transform(p: Vec2(1.5, 0)), speculativeDistance: 0.02).count == 0)
    }

    @Test func coincidentShapesGiveAUnitNormal() {
        let all = [ConvexShape.circle(radius: 0.5), .circle(radius: 0), .capsule(from: Vec2(-1, 0), to: Vec2(1, 0), radius: 0.2),
                   .segment(from: Vec2(-1, 0), to: Vec2(1, 0)), .segment(from: Vec2(0, 0), to: Vec2(0, 0)), .box(width: 1, height: 1), .box(width: 0, height: 0)]
        for a in all { for b in all {
            let m = collide(a, .identity, b, .identity, speculativeDistance: 0.02)
            #expect(m.count > 0 && abs(m.normal.length - 1) < 1e-5)
            #expect(m.p0.separation.isFinite && m.p0.point.x.isFinite && m.p0.point.y.isFinite)
        } }
    }
}

struct RayTests {
    /// Sphere tracing: steps along the ray by the distance to the shape.
    private func march(_ s: ConvexShape, _ a: Vec2, _ b: Vec2) -> Float? {
        let length = (b - a).length
        guard s.signedDistance(a).distance > 0 else { return nil }
        var t: Float = 0
        for _ in 0..<3000 where t <= length {
            let d = s.signedDistance(a + t / length * (b - a)).distance
            if d < 2e-5 { return t / length }
            t += d
        }
        return nil
    }
    @Test func matchesMarching() {
        var rng = Random(4)
        for _ in 0..<2000 {
            let s = rng.shape(), a = rng.vec(3), b = rng.vec(3)
            let hit = s.rayCast(from: a, to: b), expected = march(s, a, b)
            #expect((hit == nil) == (expected == nil))
            guard let hit, let expected else { continue }
            #expect(abs(hit.fraction - expected) * (b - a).length < 5e-3)
            #expect(hit.normal.dot(b - a) < 0)
            if s.radius > 0 { #expect((hit.normal - s.signedDistance(a + hit.fraction * (b - a)).normal).length < 0.05) }
        }
    }
    @Test func insideOrPointlessRaysMiss() {
        let b = ConvexShape.box(width: 1, height: 1)
        #expect(b.rayCast(from: .zero, to: Vec2(5, 0)) == nil)
        #expect(b.rayCast(from: Vec2(2, 0), to: Vec2(2, 0)) == nil)
        #expect(abs(b.rayCast(from: Vec2(-2.5, 0), to: Vec2(1.5, 0))!.fraction - 0.5) < 1e-6)
    }
}

struct TimeOfImpactTests {
    private let still = Sweep(c0: .zero, c1: .zero, q0: .identity, q1: .identity, localCenter: .zero)

    @Test func bulletStopsAtAThinWall() {
        let wall = ConvexShape.segment(from: Vec2(0, -1), to: Vec2(0, 1)), ball = ConvexShape.circle(radius: 0.1)
        let shot = Sweep(c0: Vec2(-5, 0), c1: Vec2(5, 0), q0: .identity, q1: .identity, localCenter: .zero)
        // The surface is a slop's width away when the center is at −0.105.
        #expect(abs(timeOfImpact(wall, still, ball, shot) - 0.4895) < 1e-4)
        #expect(abs(timeOfImpact(ball, shot, wall, still) - 0.4895) < 1e-4)
    }
    @Test func spinningRodHitsWhereTrigonometrySays() {
        // Half-length 1, turning toward a floor 0.5 below: the tip reaches it at asin(0.5 − slop).
        let rod = ConvexShape.segment(from: Vec2(-1, 0), to: Vec2(1, 0)), floor = ConvexShape.segment(from: Vec2(-5, -0.5), to: Vec2(5, -0.5))
        let spin = Sweep(c0: .zero, c1: .zero, q0: .identity, q1: Rot(1), localCenter: .zero)
        let tip = 0.5 - K.linearSlop
        #expect(abs(timeOfImpact(floor, still, rod, spin) - Vec2((1 - tip * tip).squareRoot(), tip).angle) < 1e-3)
    }
    @Test func overlappingOrPartingGivesOne() {
        let b = ConvexShape.box(width: 1, height: 1)
        let away = Sweep(c0: Vec2(2, 0), c1: Vec2(9, 0), q0: .identity, q1: Rot(1), localCenter: .zero)
        let inside = Sweep(c0: Vec2(0.9, 0), c1: Vec2(-9, 0), q0: .identity, q1: .identity, localCenter: .zero)
        #expect(timeOfImpact(b, still, b, away) == 1)
        #expect(timeOfImpact(b, still, b, inside) == 1)
    }
    /// Through the whole engine: a box may hit with one corner, stop there, and must still not get through in the next step.
    @Test func fastBoxesDoNotTunnel() {
        for k in 0..<20 {
            let world = World()
            world.gravity = .zero
            world.addShape(world.addBody(BodyDef(type: .fixed)), .segment(from: Vec2(0, -50), to: Vec2(0, 50)))
            var def = BodyDef(position: Vec2(-3 - 0.031 * Float(k), 0), angle: Float(k))
            def.linearVelocity = Vec2(20 + 10 * Float(k), 7)
            def.angularVelocity = Float(3 * k) - 30
            let box = world.addBody(def)
            world.addShape(box, .box(width: 0.2, height: 0.2))
            for _ in 0..<20 { world.step(1.0 / 60) }
            #expect(world.center(box).x < 0)
        }
    }
    @Test func neverLate() {
        var rng = Random(5)
        var hits = 0
        for _ in 0..<400 {
            let a = rng.shape(), b = rng.shape()
            func sweep(_ s: ConvexShape) -> Sweep {
                let c = rng.vec(3), q = Rot(rng.float(-3, 3))
                return Sweep(c0: c, c1: c + rng.vec(6), q0: q, q1: q.times(Rot(rng.float(-2.5, 2.5))), localCenter: s.centroid)
            }
            let sa = sweep(a), sb = sweep(b)
            func gapAt(_ t: Float) -> Float {
                gap(collide(a, sa.transform(at: t, turn: sa.turn), b, sb.transform(at: t, turn: sb.turn), speculativeDistance: .infinity))
            }
            let t = timeOfImpact(a, sa, b, sb)
            guard gapAt(0) > 1.2 * K.linearSlop else { #expect(t == 1); continue }
            for k in 0...100 { #expect(gapAt(t * Float(k) / 100) > 0.9 * K.linearSlop) }
            if t < 1 { hits += 1 }
        }
        #expect(hits > 20)
    }
}
private extension Vec2 { var angle: Float { Rot(c: x, s: y).angle } }

struct BroadPhaseTests {
    private struct Proxy { var shape: Int32; var box: AABB; var padded: AABB; var moved = true }

    @Test func pairsMatchBruteForce() {
        let tree = BroadPhase()
        var rng = Random(6)
        var proxies: [Int32: Proxy] = [:], nextShape: Int32 = 0
        for _ in 0..<60 {
            for _ in 0..<12 {
                let c = rng.vec(6), h = Vec2(rng.float(0, 1), rng.float(0, 1))
                let box = AABB(lower: c - h, upper: c + h), margin: Float = rng.float(0, 1) < 0.3 ? 0 : 0.1
                proxies[tree.createProxy(box, margin: margin, shape: nextShape)] = Proxy(shape: nextShape, box: box, padded: box.expanded(by: margin))
                nextShape += 1
            }
            for id in proxies.keys.sorted() {
                var p = proxies[id]!
                if rng.float(0, 1) < 0.1 { tree.destroyProxy(id); proxies[id] = nil; continue }
                let d = rng.vec(0.1)
                p.box = AABB(lower: p.box.lower + d, upper: p.box.upper + d)
                if tree.moveProxy(id, to: p.box, margin: 0.1) { p.padded = p.box.expanded(by: 0.1); p.moved = true }
                #expect(p.padded.contains(p.box))
                proxies[id] = p
            }
            #expect(tree.isConsistent())

            let all = proxies.keys.sorted().map { proxies[$0]! }
            var expected = Set<[Int32]>()
            for i in 0..<all.count { for j in 0..<i where (all[i].moved || all[j].moved) && all[i].padded.overlaps(all[j].padded) {
                expected.insert([min(all[i].shape, all[j].shape), max(all[i].shape, all[j].shape)])
            } }
            var found: [[Int32]] = []
            tree.updatePairs { found.append([$0, $1]) }
            #expect(found.count == expected.count && Set(found) == expected)
            for id in proxies.keys { proxies[id]!.moved = false }

            let c = rng.vec(6), box = AABB(lower: c - 1, upper: c + 1)
            var seen: [Int32] = []
            tree.query(box) { seen.append($0); return true }
            #expect(seen.sorted() == all.filter { $0.padded.overlaps(box) }.map(\.shape).sorted())

            // Nearest box along a ray, with clipping, against testing every box.
            let a = rng.vec(8), b = rng.vec(8)
            func hit(_ p: AABB) -> Float? {
                ConvexShape.box(width: p.upper.x - p.lower.x, height: p.upper.y - p.lower.y, center: p.center).rayCast(from: a, to: b)?.fraction
            }
            let padded = Dictionary(uniqueKeysWithValues: all.map { ($0.shape, $0.padded) })
            var nearest: Float = 1
            tree.rayCast(from: a, to: b) { shape, limit in
                nearest = min(nearest, hit(padded[shape]!) ?? 1)
                return min(limit, nearest)
            }
            #expect(nearest == all.reduce(1) { min($0, hit($1.padded) ?? 1) })
        }
        var found = 0
        tree.updatePairs { _, _ in found += 1 }
        #expect(found == 0)
    }

    /// Identical and nested boxes give the heuristic nothing to go by, and a sorted line is the usual worst case.
    @Test func staysShallow() {
        let layouts: [(Int) -> AABB] = [
            { _ in AABB(lower: .zero, upper: Vec2(1, 1)) },
            { AABB(lower: Vec2(repeating: -Float($0)), upper: Vec2(repeating: Float($0))) },
            { AABB(lower: Vec2(Float($0), 0), upper: Vec2(Float($0) + 0.5, 1)) },
        ]
        for layout in layouts {
            let tree = BroadPhase()
            let ids = (0..<2000).map { tree.createProxy(layout($0), margin: 0.1, shape: Int32($0)) }
            #expect(tree.height <= 30)
            for id in ids { tree.destroyProxy(id) }
            #expect(tree.height == 0 && tree.isConsistent())
        }
    }

    @Test func toleratesNonsense() {
        let tree = BroadPhase()
        tree.destroyProxy(5)
        #expect(!tree.moveProxy(-1, to: AABB(lower: .zero, upper: .zero), margin: 0))
        tree.query(AABB(lower: .zero, upper: .zero)) { _ in true }
        tree.updatePairs { _, _ in }
        let p = tree.createProxy(AABB(lower: Vec2(.nan, 0), upper: Vec2(1, 1)), margin: 0.1, shape: 0)
        #expect(!tree.moveProxy(p, to: AABB(lower: .zero, upper: Vec2(.infinity, 0)), margin: 0.1))
        #expect(tree.isConsistent())
    }
}
