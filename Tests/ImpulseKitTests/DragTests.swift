import Testing
@testable import ImpulseKit

/// Thrown things against theory: falling and flying through air, and the lift of a spinning ball.
/// The drag formula itself, wind, and drag off center are tested in `FlightTests.swift`.
struct DragTests {
    /// Short steps, as a throw is fast and a spin of 300 rad/s is above the limit at 1/60 s.
    let dt: Float = 1 / 120
    let g: Float = 9.81

    /// A baseball by default: 145 g, 73 mm across.
    private struct TestBall {
        var mass: Float = 0.145
        var radius: Float = 0.0366
        var coefficient: Float = 0.35
        var spin: Float = 0
        var feelsSpin = true
        var dragArea: Float { Flight.ballDragArea(radius: radius, coefficient: coefficient) }
    }

    private func add(_ ball: TestBall, to w: World, at p: Vec2 = .zero, velocity: Vec2 = .zero) -> BodyID {
        var def = BodyDef(position: p)
        def.linearVelocity = velocity
        def.angularVelocity = ball.spin
        let id = w.addBody(def)
        w.addShape(id, .circle(radius: ball.radius), ShapeDef(density: ball.mass / (.pi * ball.radius * ball.radius)))
        w.flight.setDrag(id, area: ball.dragArea)
        if ball.feelsSpin { w.flight.setSpinLift(id, radius: ball.radius) }
        return id
    }

    private func velocity(_ speed: Float, degrees: Float) -> Vec2 {
        speed * Rot(degrees * .pi / 180).rotate(Vec2(1, 0))
    }

    /// Throws from height 0 and returns how far it is when it comes back there.
    private func range(_ ball: TestBall = TestBall(), speed: Float, degrees: Float, air: Air = .vacuum) -> Float {
        let w = World()
        w.flight.air = air
        let id = add(ball, to: w, velocity: velocity(speed, degrees: degrees))
        var last = Vec2.zero
        for _ in 0..<(120 * 60) {
            w.step(dt)
            let p = w.center(id)
            if p.y <= 0 { return last.x + (p.x - last.x) * last.y / (last.y - p.y) }
            last = p
        }
        return .nan
    }

    // MARK: Falling

    /// From rest in air: v(t) = v_t·tanh(g·t/v_t) and y(t) = −(v_t²/g)·ln cosh(g·t/v_t).
    @Test func aFallFollowsTheTanhLaw() {
        let w = World(), ball = TestBall(mass: 0.0027, radius: 0.02, coefficient: 0.47)
        w.flight.air = .earth
        let id = add(ball, to: w)
        let vt = Flight.terminalSpeed(mass: ball.mass, dragArea: ball.dragArea)
        #expect(abs(vt - 8.56) < 0.02, "\(vt)")
        for i in 1...360 {
            w.step(dt)
            guard i % 60 == 0 else { continue }
            let x = g * Float(i) * dt / vt
            let lnCosh = x + _log(0.5 * (1 + _exp(-2 * x)))
            #expect(abs(-w.linearVelocity(id).y - vt * _tanh(x)) < 0.005 * vt, "speed at \(Float(i) * dt) s")
            // Gravity acts a substep (2 ms) early, which puts the ball slightly ahead of the exact curve.
            let fallen = vt * vt / g * lnCosh
            #expect(abs(-w.center(id).y - fallen) < 0.003 * fallen + 0.006, "distance at \(Float(i) * dt) s: \(w.center(id).y)")
        }
    }

    /// Terminal speed goes with 1/√ρ, so where the air has thinned to 1/e a ball falls √e as fast.
    @Test func thinnerAirLetsABallFallFaster() {
        func speed(from height: Float) -> Float {
            let w = World()
            w.flight.air = Air(density: 1.225, scaleHeight: 1000)
            let id = add(TestBall(mass: 0.0027, radius: 0.02, coefficient: 0.47), to: w, at: Vec2(0, height))
            for _ in 0..<(120 * 5) { w.step(dt) }
            return -w.linearVelocity(id).y
        }
        let low = speed(from: 40), high = speed(from: 1040)
        #expect(abs(high / low - _exp(0.5)) < 0.02, "\(high / low)")
    }

    // MARK: Throwing

    /// Without air: range v²·sin 2θ/g.
    @Test(arguments: [Float(15), 30, 45, 60, 75])
    func rangeWithoutAir(degrees: Float) {
        let r = range(speed: 30, degrees: degrees)
        let theory = 900 * _sin(2 * degrees * .pi / 180) / g
        #expect(abs(r - theory) < 0.003 * theory, "\(r) \(theory)")
    }

    @Test func complementaryAnglesLandTogetherOnlyWithoutAir() {
        #expect(abs(range(speed: 30, degrees: 30) - range(speed: 30, degrees: 60)) < 0.1)
        // In air the high throw spends longer being slowed.
        #expect(range(speed: 30, degrees: 30, air: .earth) > range(speed: 30, degrees: 60, air: .earth) + 2)
    }

    @Test func airShortensAThrowAndLowersTheBestAngle() {
        let angles = Array(stride(from: Float(25), through: 55, by: 1))
        func best(_ air: Air) -> (angle: Float, range: Float) {
            angles.map { ($0, range(speed: 45, degrees: $0, air: air)) }.max { $0.1 < $1.1 }!
        }
        let vacuum = best(.vacuum), air = best(.earth)
        #expect(abs(vacuum.angle - 45) <= 1)
        #expect(air.angle < 43 && air.angle > 35, "\(air)")
        #expect(air.range < 0.65 * vacuum.range, "\(air) \(vacuum)")
    }

    @Test func headwindShortensAndTailwindLengthens() {
        func inWind(_ x: Float) -> Float { range(speed: 30, degrees: 45, air: Air(density: 1.225, wind: Vec2(x, 0))) }
        let head = inWind(-8), calm = inWind(0), tail = inWind(8)
        #expect(head < calm - 5 && calm < tail - 5, "\(head) \(calm) \(tail)")
    }

    // MARK: Spin

    @Test func backspinCarriesAndTopspinDives() {
        // A golf ball struck low and hard, at 2,700 rpm either way.
        var ball = TestBall(mass: 0.0459, radius: 0.02135, coefficient: 0.25)
        func carry(_ spin: Float) -> Float { ball.spin = spin; return range(ball, speed: 60, degrees: 12, air: .earth) }
        let back = carry(283), none = carry(0), top = carry(-283)
        #expect(back > 1.3 * none && top < 0.7 * none, "\(back) \(none) \(top)")
    }

    /// Lift is ½ρ·πr²·C_L·u², across the motion: up for backspin when flying to the right.
    @Test func spinLiftIsAsStrongAsTheFormula() {
        for spin in [Float(200), -200] {
            let w = World(), ball = TestBall(spin: spin)
            w.gravity = .zero
            w.flight.air = .earth
            let id = add(ball, to: w, velocity: Vec2(40, 0))
            w.step(1e-4)
            let c = Flight.spinLiftCoefficient(ball.radius * spin / 40)
            let theory = 0.5 * 1.225 * .pi * ball.radius * ball.radius * c * 1600
            let f = w.flight.forces(on: id)
            #expect(abs(f.lift.y - theory) < 0.01 * abs(theory), "\(f.lift) \(theory)")
            #expect(abs(f.lift.x) < 0.01 * abs(theory) && f.drag.x < 0 && f.thrust == .zero)
        }
    }

    @Test func liftCoefficientGrowsAndLevelsOff() {
        #expect(Flight.spinLiftCoefficient(0) == 0)
        #expect(abs(Flight.spinLiftCoefficient(0.2) - 0.21) < 0.03) // 0.09 + 0.6·S
        #expect(Flight.spinLiftCoefficient(-0.2) == -Flight.spinLiftCoefficient(0.2))
        #expect(Flight.spinLiftCoefficient(0.3) > Flight.spinLiftCoefficient(0.2))
        #expect(abs(Flight.spinLiftCoefficient(1000) - 1 / 2.32) < 1e-3)
        #expect(abs(Flight.spinLiftCoefficient(-.infinity) + 1 / 2.32) < 1e-3)
        #expect(Flight.spinLiftCoefficient(.nan) == 0)
    }

    /// With no gravity and no drag, spin lift alone bends the path into a circle: the direction
    /// changes with the sign of the spin, and the speed stays what it was.
    @Test func spinBendsThePathButNeverAddsSpeed() {
        var ends: [Vec2] = []
        for spin in [Float(150), -150] {
            let w = World()
            w.gravity = .zero
            w.flight.air = .earth
            let id = add(TestBall(coefficient: 0, spin: spin), to: w, velocity: Vec2(30, 0))
            var fastest: Float = 0
            for _ in 0..<600 { w.step(dt); fastest = max(fastest, w.linearVelocity(id).length) }
            #expect(fastest < 30 * 1.0005 && w.linearVelocity(id).length > 30 * 0.9995, "\(fastest)")
            ends.append(w.center(id))
        }
        #expect(ends[0].y > 10 && abs(ends[0].y + ends[1].y) < 0.05 && abs(ends[0].x - ends[1].x) < 0.05, "\(ends)")
    }

    /// The stiff cases: a ball as light as a feather, and one at the engine's top speed.
    @Test(arguments: [(Float(1e-5), Float(50)), (1e-5, 1000), (0.0027, 1000), (0.145, 1000)])
    func spinLiftStaysCalm(mass: Float, speed: Float) {
        for coefficient in [Float(0), 0.47] {
            let w = World()
            w.gravity = .zero
            w.flight.air = Air(density: 1.225, wind: Vec2(-5, 0))
            let id = add(TestBall(mass: mass, radius: 0.05, coefficient: coefficient, spin: 300), to: w, velocity: Vec2(speed - 5, 0))
            var before = speed
            for _ in 0..<600 {
                w.step(dt)
                // Measured through the air, where the lift does no work.
                let through = (w.linearVelocity(id) - w.flight.air.wind).length
                #expect(through <= before * 1.0001 + 1e-4)
                before = through
            }
            let p = w.center(id)
            #expect(p.x.isFinite && p.y.isFinite && abs(w.angularVelocity(id)) <= 300)
        }
    }

    @Test func aBallWithoutSpinFliesLikeOneThatDoesNotFeelIt() {
        var paths: [Vec2] = []
        for feels in [true, false] {
            let w = World()
            w.flight.air = .earth
            let id = add(TestBall(feelsSpin: feels), to: w, velocity: Vec2(20, 20))
            for _ in 0..<240 { w.step(dt) }
            paths.append(w.center(id))
            #expect(w.flight.forces(on: id).lift == .zero)
        }
        #expect(paths[0] == paths[1])
    }

    /// At 45 m/s a baseball's spin fades to 1/e in 20 to 25 s, so to about 0.96 in one second.
    @Test func airSlowsTheSpin() {
        let w = World()
        w.gravity = .zero
        w.flight.air = .earth
        // The engine's ball is a disc, ½mr². A real one, 0.4mr², loses its spin a quarter faster.
        let id = add(TestBall(coefficient: 0, spin: 200), to: w, velocity: Vec2(45, 0))
        for _ in 0..<120 { w.step(dt) }
        let left = w.angularVelocity(id) / 200
        #expect(left < 0.975 && left > 0.95, "\(left)")
    }

    @Test func aSpinningBallFollowsItsPrediction() {
        let w = World(), ball = TestBall(spin: 210)
        w.flight.air = Air(density: 1.225, scaleHeight: 500, wind: Vec2(-4, 0))
        let start = Vec2(0, 1), v = velocity(40, degrees: 30)
        let id = add(ball, to: w, at: start, velocity: v)
        var q = PathQuery(position: start, velocity: v)
        q.mass = w.mass(id); q.dragArea = ball.dragArea; q.dt = dt; q.duration = 3; q.stopsAtShapes = false
        let path = w.predictPath(q, spin: Flight.Spin(radius: ball.radius, rate: ball.spin, inertia: w.inertia(id)))
        #expect(path.points.count == 361)
        var worst: Float = 0
        for i in 1...360 {
            w.step(dt)
            worst = max(worst, (w.center(id) - path.points[i].position).length)
        }
        #expect(worst < 5e-3, "\(worst)")
        // And it is not the path of a ball without spin.
        #expect((w.predictPath(q).points[360].position - path.points[360].position).length > 3)
    }

    @Test func spinPredictionStopsAtTheGroundAndToleratesNonsense() {
        let w = World(), ground = w.addBody(BodyDef(type: .fixed))
        w.addShape(ground, .box(width: 1000, height: 2, center: Vec2(0, -1)))
        w.flight.air = .earth
        var q = PathQuery(position: Vec2(0, 1), velocity: Vec2(20, 10))
        q.mass = 0.145; q.dragArea = 0.0015; q.duration = 20
        let path = w.predictPath(q, spin: Flight.Spin(radius: 0.0366, rate: 200))
        #expect(path.hit != nil && abs(path.points.last?.position.y ?? 1) < 1e-3)
        for bad in [Flight.Spin(radius: 0, rate: 200), Flight.Spin(radius: .nan, rate: 200), Flight.Spin(radius: 0.04, rate: .nan)] {
            // Falls back to the flight without spin.
            #expect(w.predictPath(q, spin: bad).points == w.predictPath(q).points)
        }
        q.mass = 0
        #expect(w.predictPath(q, spin: Flight.Spin(radius: 0.04, rate: 200)).points.allSatisfy { $0.position.x.isFinite })
        q.mass = 1; q.dt = .nan
        #expect(w.predictPath(q, spin: Flight.Spin(radius: 0.04, rate: 200)).points.isEmpty)
    }

    // MARK: Switching on and off

    @Test func dragAndSpinComeAndGoSeparately() {
        let w = World()
        w.flight.air = .earth
        let id = add(TestBall(feelsSpin: false), to: w)
        #expect(w.flight.spinLiftRadius(of: id) == 0)
        w.flight.setSpinLift(id, radius: 0.04)
        #expect(w.flight.spinLiftRadius(of: id) == 0.04 && w.flight.dragArea(of: id) > 0)
        // New drag keeps the spin setting, and no drag leaves it alone.
        w.flight.setDrag(id, area: 0.5)
        #expect(w.flight.spinLiftRadius(of: id) == 0.04 && w.flight.dragArea(of: id) == 0.5)
        w.flight.setDrag(id, area: nil)
        #expect(w.flight.spinLiftRadius(of: id) == 0.04 && w.flight.dragArea(of: id) == 0 && w.flight.hasParts)
        w.flight.setSpinLift(id, radius: nil)
        #expect(!w.flight.hasParts)
        for bad in [Float.nan, -1, .infinity, 0] {
            w.flight.setDrag(id, area: bad); w.flight.setSpinLift(id, radius: bad)
            #expect(!w.flight.hasParts)
        }
        // A removed body takes its entry with it, and its old id does nothing.
        w.flight.setSpinLift(id, radius: 0.04)
        w.removeBody(id)
        w.step(dt)
        #expect(!w.flight.hasParts)
        w.flight.setSpinLift(id, radius: 0.04)
        #expect(!w.flight.hasParts && w.flight.spinLiftRadius(of: id) == 0)
    }

    @Test func spinNeedsAirAndSomethingThatMoves() {
        let plain = World(), spinning = World()
        let a = add(TestBall(spin: 200, feelsSpin: false), to: plain, velocity: Vec2(10, 10))
        let b = add(TestBall(spin: 200), to: spinning, velocity: Vec2(10, 10))
        for _ in 0..<120 { plain.step(dt); spinning.step(dt) }
        #expect(plain.center(a) == spinning.center(b) && spinning.angularVelocity(b) == plain.angularVelocity(a))

        let w = World()
        w.flight.air = .earth
        let fixed = w.addBody(BodyDef(type: .fixed, position: Vec2(0, 5)))
        w.flight.setSpinLift(fixed, radius: 1); w.flight.setDrag(fixed, area: 1)
        // A massless body has nothing to push on.
        var def = BodyDef(position: .zero)
        def.linearVelocity = Vec2(5, 0); def.angularVelocity = 100
        let empty = w.addBody(def)
        w.flight.setSpinLift(empty, radius: 1)
        for _ in 0..<60 { w.step(dt) }
        #expect(w.center(fixed) == Vec2(0, 5))
        #expect(w.center(empty).x.isFinite && w.center(empty).y.isFinite)
        #expect(w.flight.forces(on: fixed) == FlightForces())
    }

    /// Switching spin lift on wakes a sleeping ball, so that the next wind can carry it.
    @Test func settingItWakesTheBody() {
        let w = World(), ground = w.addBody(BodyDef(type: .fixed))
        w.addShape(ground, .box(width: 20, height: 1, center: Vec2(0, -0.5)))
        let id = w.addBody(BodyDef(position: Vec2(0, 0.1)))
        w.addShape(id, .circle(radius: 0.1))
        for _ in 0..<240 { w.step(dt) }
        #expect(!w.isAwake(id))
        w.flight.setSpinLift(id, radius: 0.1)
        #expect(w.isAwake(id))
    }

    @Test func ballNumbers() {
        #expect(abs(Flight.ballDragArea(radius: 0.11) - 0.01787) < 1e-4)
        #expect(Flight.terminalSpeed(mass: 1, dragArea: 0) == .infinity)
        #expect(Flight.terminalSpeed(mass: 1, dragArea: 1, density: 0) == .infinity)
    }
}
