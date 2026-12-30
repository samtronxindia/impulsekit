import Testing
@testable import ImpulseKit

struct MathTests {
    @Test func rotationRoundTrip() {
        let xf = Transform(p: Vec2(3, -2), q: Rot(0.7)), v = Vec2(1.5, 0.25)
        #expect((xf.unapply(xf.apply(v)) - v).length < 1e-6)
        #expect(abs(xf.q.angle - 0.7) < 1e-6)
    }
    @Test func signedDistanceToBox() {
        let b = ConvexShape.box(width: 2, height: 1)
        #expect(abs(b.signedDistance(Vec2(2, 0)).distance - 1) < 1e-5)
        #expect(abs(b.signedDistance(.zero).distance + 0.5) < 1e-5)
        #expect(abs(b.signedDistance(Vec2(4, 4.5)).distance - 5) < 1e-5)
    }
}
