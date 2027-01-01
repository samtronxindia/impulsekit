import Testing
@testable import ImpulseKit

/// Wings, control surfaces and propellers against the theory of flight.
struct WingTests {
    let dt: Float = 1 / 120
    let g: Float = 9.81
    let rho: Float = 1.225
    private typealias Airfoil = Flight.Airfoil
    private typealias Wing = Flight.Wing

    // MARK: Things that fly

    /// A body of a given mass whose center of mass is its origin.
    private func body(_ w: World, mass: Float, length: Float, at p: Vec2 = .zero, angle: Float = 0, velocity: Vec2 = .zero) -> BodyID {
        var def = BodyDef(position: p, angle: angle)
        def.linearVelocity = velocity
        let b = w.addBody(def)
        w.addShape(b, .box(width: length, height: length / 10), ShapeDef(density: mass / (length * length / 10)))
        return b
    }

    private struct Plane {
        var body: BodyID
        var main: Flight.WingID
        var tail: Flight.WingID
    }

    /// A sailplane, about: 350 kg, 12 m² of wing, a tail 4.5 m behind. `tailAt` nil leaves the tail off.
    private func glider(_ w: World, tailAt: Float? = -4.5, elevator: Float = -0.03, speed: Float = 26, angle: Float = 0,
                        height: Float = 0, mass: Float = 350) -> Plane {
        let b = body(w, mass: mass, length: 4, at: Vec2(0, height), angle: angle, velocity: Vec2(speed, 0))
        let foil = Airfoil(aspectRatio: 20, stallAngle: 0.23, zeroLiftAngle: -0.05, profileDrag: 0.01, efficiency: 0.85)
        let main = w.flight.addWing(b, Wing(position: Vec2(0.1, 0), angle: 0.02, area: 12, airfoil: foil))
        var tail = Flight.WingID(serial: 0)
        if let tailAt {
            tail = w.flight.addWing(b, Wing(position: Vec2(tailAt, 0), area: 1.4, airfoil: Airfoil(aspectRatio: 5)))
            w.flight.setDeflection(tail, elevator)
        }
        return Plane(body: b, main: main, tail: tail)
    }

    private func airWorld(_ air: Air = .earth, gravity: Bool = true) -> World {
        let w = World()
        w.flight.air = air
        if !gravity { w.gravity = .zero }
        return w
    }

    private func run(_ w: World, seconds: Float, each: (Int) -> Void = { _ in }) {
        for i in 0..<Int((seconds / dt).rounded()) { w.step(dt); each(i) }
    }

    // MARK: The curve

    /// Slope 2π·AR/(AR + 2), nothing at the zero-lift angle, the peak exactly at the stall angle.
    @Test(arguments: [Float(1.5), 7, 22])
    func liftRisesInALineToAPeakAtTheStall(aspectRatio: Float) {
        let foil = Airfoil(aspectRatio: aspectRatio, stallAngle: 0.27, zeroLiftAngle: -0.04)
        #expect(abs(foil.liftSlope - 2 * .pi * aspectRatio / (aspectRatio + 2)) < 1e-5)
        #expect(abs(foil.coefficients(at: -0.04).lift) < 1e-6)
        for a: Float in [-0.1, 0, 0.1, 0.2] {
            #expect(abs(foil.coefficients(at: a).lift - foil.liftSlope * (a + 0.04)) < 1e-4)
        }
        #expect(abs(foil.coefficients(at: 0.27).lift - foil.maxLift) < 1e-4)
        #expect(foil.coefficients(at: 0.26).lift < foil.maxLift && foil.coefficients(at: 0.29).lift < foil.maxLift)
        #expect(!foil.coefficients(at: 0.269).isStalled && foil.coefficients(at: 0.271).isStalled)
        // Drag: friction plus C_L²/(π·e·AR).
        let c = foil.coefficients(at: 0.1)
        #expect(abs(c.drag - (0.01 + c.lift * c.lift / (.pi * 0.8 * aspectRatio))) < 1e-5)
    }

    @Test func liftCollapsesAndDragJumpsPastTheStall() {
        let foil = Airfoil(aspectRatio: 7, stallAngle: 0.27)
        let before = foil.coefficients(at: 0.26), after = foil.coefficients(at: 0.27 + 0.14)
        #expect(after.lift < 0.75 * before.lift && after.drag > 3 * before.drag, "\(before) \(after)")
        // From there on a flat plate, broadside included and backwards too.
        for a: Float in [0.6, 1, .pi / 2, 2.5, 3, -0.8, -2.9] {
            let c = foil.coefficients(at: a)
            #expect(abs(c.lift - _sin(2 * a)) < 1e-4)
            #expect(abs(c.drag - (0.01 + 2 * _sin(a) * _sin(a))) < 1e-4)
        }
        // No jumps anywhere: a small change of angle is a small change of force.
        for shift: Float in [-0.25, 0, 0.25] {
            var last = foil.coefficients(at: -.pi, shift: shift)
            for i in 1...6283 {
                let c = foil.coefficients(at: -.pi + Float(i) * 0.001, shift: shift)
                #expect(abs(c.lift - last.lift) < 0.02 && abs(c.drag - last.drag) < 0.02, "at \(i)")
                last = c
            }
        }
    }

    /// The control shifts the line by its effect times the deflection; the peak rises half as much.
    @Test func aFlapLiftsTheCurveAndLowersTheStallAngle() {
        let wing = Wing(area: 1, airfoil: Airfoil(aspectRatio: 7, stallAngle: 0.27), controlEffect: 0.5)
        let clean = wing.coefficients(at: 0.05), flapped = wing.coefficients(at: 0.05, deflection: 0.3)
        #expect(abs(flapped.lift - clean.lift - wing.airfoil.liftSlope * 0.15) < 1e-4)
        #expect(flapped.drag > clean.drag + 0.02)
        func peak(_ d: Float) -> (angle: Float, lift: Float) {
            (0..<500).map { Float($0) * 0.001 }.map { ($0, wing.coefficients(at: $0, deflection: d).lift) }.max { $0.1 < $1.1 }!
        }
        #expect(abs(peak(0.3).lift - peak(0).lift - wing.airfoil.liftSlope * 0.075) < 1e-2)
        #expect(abs(peak(0.3).angle - 0.195) < 2e-3)
        // A symmetric section is symmetric, controls included.
        let up = wing.coefficients(at: 0.2, deflection: 0.3), down = wing.coefficients(at: -0.2, deflection: -0.3)
        #expect(abs(up.lift + down.lift) < 1e-5 && abs(up.drag - down.drag) < 1e-5)
    }

    // MARK: Forces

    /// Lift ½ρu²·S·C_L across the airflow and drag ½ρu²·S·C_D against it, whichever way it flies.
    @Test(arguments: [Float(-0.2), 0.05, 0.2, 0.5, 2], [Float(0), 0.7, 3])
    func forcesMatchTheFormulas(alpha: Float, heading: Float) {
        let w = airWorld(gravity: false)
        let v = 30 * Rot(heading).rotate(Vec2(1, 0))
        let b = body(w, mass: 1000, length: 4, angle: heading + alpha, velocity: v)
        let wing = Wing(area: 10, airfoil: Airfoil(aspectRatio: 7))
        let id = w.flight.addWing(b, wing)
        w.substeps = 1
        w.step(1e-4)
        let c = wing.airfoil.coefficients(at: alpha), q = 0.5 * rho * 900 * 10
        let s = w.flight.wingState(id), f = w.flight.forces(on: b)
        #expect(abs(s.angleOfAttack - alpha) < 1e-3)
        #expect((s.lift - q * c.lift * v.normalized.leftPerp).length < 2e-3 * q, "\(s.lift)")
        #expect((s.drag + q * c.drag * v.normalized).length < 2e-3 * q, "\(s.drag)")
        #expect(f.lift == s.lift && f.drag == s.drag && f.thrust == .zero)
        #expect(s.isStalled == c.isStalled && abs(s.airspeed - 30) < 1e-3)
        // And the body really felt them: Δv = F·t/m.
        #expect((w.linearVelocity(b) - v - (s.lift + s.drag) * 1e-4 / 1000).length < 1e-4)
    }

    /// Only motion through the air counts, and it includes the spin at the wing's own place.
    @Test func windAndSpinChangeTheAngleOfAttack() {
        let w = airWorld(Air(density: rho, wind: Vec2(-10, 0)), gravity: false)
        w.substeps = 1
        let b = body(w, mass: 1000, length: 4, velocity: Vec2(20, 0))
        let id = w.flight.addWing(b, Wing(position: Vec2(-5, 0), area: 1))
        w.step(1e-4)
        #expect(abs(w.flight.wingState(id).airspeed - 30) < 1e-3)
        #expect(abs(w.flight.wingState(id).angleOfAttack) < 1e-3)
        // Nose rising at 0.6 rad/s: a tail 5 m behind moves down at 3 m/s and meets the air from below.
        w.setAngularVelocity(b, 0.6)
        w.step(1e-4)
        #expect(abs(w.flight.wingState(id).angleOfAttack - 0.1) < 2e-3)
        #expect(w.flight.wingState(id).lift.y > 0)
    }

    @Test func noForceInAVacuumOrAtRest() {
        let plain = airWorld(.vacuum), winged = airWorld(.vacuum)
        let a = body(plain, mass: 1, length: 1, velocity: Vec2(9, 4)), b = body(winged, mass: 1, length: 1, velocity: Vec2(9, 4))
        let id = winged.flight.addWing(b, Wing(area: 3))
        winged.flight.setThrottle(winged.flight.addPropeller(b, .init(staticThrust: 50, topSpeed: 90)), 1)
        for _ in 0..<60 { plain.step(dt); winged.step(dt) }
        #expect(plain.transform(a) == winged.transform(b))
        #expect(winged.flight.wingState(id).lift == .zero && winged.flight.forces(on: b).thrust == .zero)
        // At rest in still air, without gravity, nothing pushes.
        let still = airWorld(gravity: false), c = body(still, mass: 1, length: 1)
        still.flight.addWing(c, Wing(area: 3))
        let before = still.transform(c)
        for _ in 0..<30 { still.step(dt) }
        #expect(still.transform(c) == before)
    }

    // MARK: Gliding

    /// In a steady glide the total air force balances the weight. So the path slopes down by D/L
    /// (the glide ratio is L/D), and the speed is √(2·m·g·cos γ / (ρ·S·C_L)).
    @Test(arguments: [Float(-0.06), -0.03, 0])
    func aGliderSettlesToItsGlideRatio(elevator: Float) {
        let w = airWorld()
        let p = glider(w, elevator: elevator)
        run(w, seconds: 700) // The slow swing of a plane with so little drag takes minutes to die out.
        let v = w.linearVelocity(p.body), f = w.flight.forces(on: p.body)
        let slope = -v.y / v.x, ratio = f.lift.length / f.drag.length
        #expect(abs(slope * ratio - 1) < 0.02, "glides \(1 / slope), L/D \(ratio)")
        #expect((f.gravity + f.lift + f.drag).length < 0.01 * f.gravity.length)
        let main = w.flight.wingState(p.main), tail = w.flight.wingState(p.tail)
        let lifting = 12 * main.liftCoefficient + 1.4 * tail.liftCoefficient
        let expected = (2 * 350 * g / (1 + slope * slope).squareRoot() / (rho * lifting)).squareRoot()
        #expect(abs(v.length - expected) < 0.01 * expected, "\(v.length) \(expected)")
        #expect(!main.isStalled && ratio > 10)
    }

    /// Level flight needs lift = weight: the trim speed is √(2mg / (ρ·S·C_L)), and thrust = drag.
    @Test func levelFlightBalancesAllFourForces() {
        let w = airWorld()
        let p = glider(w)
        let prop = w.flight.addPropeller(p.body, .init(staticThrust: 800, topSpeed: 60))
        // A pilot who sets the throttle by the climb rate, and is slow about it.
        var throttle: Float = 0.2
        run(w, seconds: 400) { _ in
            throttle = max(0, min(1, throttle - 0.0002 * w.linearVelocity(p.body).y * dt * 10))
            w.flight.setThrottle(prop, throttle)
        }
        let v = w.linearVelocity(p.body), f = w.flight.forces(on: p.body)
        #expect(abs(v.y) < 0.1, "\(v)")
        #expect(abs(f.lift.length / f.gravity.length - 1) < 0.01)
        #expect(abs(f.thrust.length / f.drag.length - 1) < 0.05)
        let lifting = 12 * w.flight.wingState(p.main).liftCoefficient + 1.4 * w.flight.wingState(p.tail).liftCoefficient
        let expected = (2 * 350 * g / (rho * lifting)).squareRoot()
        #expect(abs(v.length - expected) < 0.01 * expected, "\(v.length) \(expected)")
    }

    // MARK: Stability

    /// The swing of the angle of attack, 0.1 to 6 s after a sharp nudge to the nose.
    private func swing(tailAt: Float?) -> (early: Float, late: Float) {
        let w = airWorld()
        // Trimmed first, by a run with the ordinary tail, then nudged.
        let p = glider(w, tailAt: tailAt, elevator: tailAt.map { $0 > 0 ? 0.03 : -0.03 } ?? 0)
        w.setAngularVelocity(p.body, 0.3)
        var early: Float = 0, late: Float = 0
        run(w, seconds: 6) { i in
            let a = abs(w.flight.wingState(p.main).angleOfAttack)
            if i < 60 { early = max(early, a) } else if i > 480 { late = max(late, a) }
        }
        return (early, late)
    }

    @Test func aTailBehindSteadiesThePlane() {
        let tail = swing(tailAt: -4.5), none = swing(tailAt: nil), ahead = swing(tailAt: 4.5)
        #expect(tail.late < 0.12, "\(tail)")
        #expect(none.late > 0.5, "\(none)")
        #expect(ahead.late > 0.5, "\(ahead)")
    }

    /// The phugoid: a disturbed plane trades height for speed and back. If the angle of attack
    /// stayed constant its period would be Lanchester's π·√2·u/g.
    ///
    /// It does not quite stay constant. While the path curves the plane must turn with it, the tail
    /// resists that turn, and the wing gives up a little angle to pay for it. Working that out with
    /// A = Σ a·S, N = −Σ a·S·x and D = Σ a·S·x² over the wings (x ahead of the center of mass)
    /// makes the period longer by √(1 + ½ρ·A·D / (m·N)): a third for a light sailplane, and next
    /// to nothing for one ten times as heavy.
    @Test(arguments: [Float(350), 3500])
    func theSlowSwingHasLanchestersPeriod(mass: Float) {
        let w = airWorld()
        let p = glider(w, speed: 26 * (mass / 350).squareRoot(), mass: mass)
        run(w, seconds: 900)
        let u = w.linearVelocity(p.body).length
        w.setLinearVelocity(p.body, w.linearVelocity(p.body) * 1.1)
        var peaks: [Float] = [], last = w.linearVelocity(p.body).length, wasRising = false
        run(w, seconds: 130) { i in
            let s = w.linearVelocity(p.body).length, rising = s > last
            // A new peak is at least a few seconds after the last; rounding makes small ones at the top.
            if wasRising, !rising, Float(i) * dt - (peaks.last ?? 0) > 5 { peaks.append(Float(i) * dt) }
            wasRising = rising; last = s
        }
        #expect(peaks.count >= 3)
        guard peaks.count >= 3 else { return }
        let period = (peaks[2] - peaks[0]) / 2, lanchester = .pi * Float(2).squareRoot() * u / g
        var a: Float = 0, n: Float = 0, d: Float = 0
        for wing in [p.main, p.tail].compactMap({ w.flight.wing($0) }) {
            let push = wing.airfoil.liftSlope * wing.area, x = wing.position.x
            a += push; n -= push * x; d += push * x * x
        }
        let theory = lanchester * (1 + 0.5 * rho * a * d / (mass * n)).squareRoot()
        #expect(abs(period / theory - 1) < 0.04, "\(period), theory \(theory), Lanchester \(lanchester)")
        if mass > 1000 { #expect(abs(period / lanchester - 1) < 0.08) }
    }

    @Test func elevatorUpRaisesTheNose() {
        let w = airWorld()
        let up = glider(w, elevator: -0.03), down = glider(w, elevator: -0.03, height: 100)
        w.flight.setDeflection(up.tail, -0.2)
        w.flight.setDeflection(down.tail, 0.14)
        #expect(w.flight.deflection(up.tail) == -0.2)
        run(w, seconds: 0.5)
        #expect(w.transform(up.body).q.angle > 0.05 && w.transform(down.body).q.angle < -0.05)
        #expect(w.linearVelocity(up.body).y > w.linearVelocity(down.body).y + 1)
    }

    // MARK: Stall speed, height and wind

    /// The slowest speed that holds the weight is √(2W / ρ·S·C_Lmax), so it grows as 1/√ρ.
    @Test func thinAirRaisesTheStallSpeed() {
        let foil = Airfoil(aspectRatio: 7, stallAngle: 0.27)
        func stallSpeed(_ density: Float) -> Float {
            // Measured: the lowest speed where some angle still lifts 1000 N with 1 m².
            let w = airWorld(Air(density: density), gravity: false)
            w.substeps = 1
            let b = body(w, mass: 1e5, length: 4, angle: 0.27), id = w.flight.addWing(b, Wing(area: 1, airfoil: foil))
            var v: Float = 10
            while v < 200 {
                w.setLinearVelocity(b, Vec2(v, 0)); w.setAngularVelocity(b, 0)
                w.setTransform(b, position: .zero, angle: 0.27)
                w.step(1e-4)
                if w.flight.wingState(id).lift.y >= 1000 { return v }
                v += 0.05
            }
            return v
        }
        let low = stallSpeed(1.225), high = stallSpeed(0.6125)
        #expect(abs(low - (2 * 1000 / (1.225 * foil.maxLift)).squareRoot()) < 0.2)
        #expect(abs(high / low - Float(2).squareRoot()) < 0.01)
    }

    /// The same trim at height gives the same angle and glide path, only faster.
    @Test func thinAirMakesTheSameGlideFaster() {
        let low = airWorld(), high = airWorld(Air(density: rho * 0.5))
        let a = glider(low), b = glider(high, speed: 36)
        run(low, seconds: 700); run(high, seconds: 900)
        let va = low.linearVelocity(a.body), vb = high.linearVelocity(b.body)
        #expect(abs(vb.length / va.length - Float(2).squareRoot()) < 0.02)
        #expect(abs((vb.y / vb.x) / (va.y / va.x) - 1) < 0.03)
    }

    /// The scale height reaches the wings: density at the wing's own altitude counts.
    @Test func liftFollowsTheDensityAtHeight() {
        let w = airWorld(Air(density: rho, scaleHeight: 1000), gravity: false)
        w.substeps = 1
        let ids = [Float(0), 1000].map { h in
            w.flight.addWing(body(w, mass: 1e4, length: 4, at: Vec2(0, h), angle: 0.1, velocity: Vec2(30, 0)), Wing(area: 1))
        }
        w.step(1e-4)
        let lift = ids.map { w.flight.wingState($0).lift.length }
        #expect(abs(lift[1] / lift[0] - 0.36788) < 1e-3)
    }

    @Test func aHeadwindCostsGroundSpeedOnly() {
        let still = airWorld(), windy = airWorld(Air(density: rho, wind: Vec2(-8, 0)))
        let a = glider(still, speed: 26), b = glider(windy, speed: 18)
        run(still, seconds: 200); run(windy, seconds: 200)
        let va = still.linearVelocity(a.body), vb = windy.linearVelocity(b.body)
        #expect((va - (vb + Vec2(8, 0))).length < 0.05, "\(va) \(vb)")
        #expect(abs(still.flight.wingState(a.main).airspeed - windy.flight.wingState(b.main).airspeed) < 0.05)
    }

    // MARK: Propellers

    /// throttle · T₀ · (ρ/1.225) · (1 − u/u_top)
    @Test func thrustFadesWithSpeedAndFollowsThrottleAndDensity() {
        let prop = Flight.Propeller(staticThrust: 2000, topSpeed: 80)
        #expect(prop.thrust(airspeed: 0) == 2000)
        #expect(abs(prop.thrust(airspeed: 40, throttle: 0.5) - 500) < 1e-3)
        #expect(abs(prop.thrust(airspeed: 20, density: 0.6125) - 750) < 1e-2)
        #expect(prop.thrust(airspeed: 90) == 0 && prop.thrust(airspeed: -30) == 2000 && prop.thrust(airspeed: 0, throttle: 7) == 2000)

        let w = airWorld(gravity: false)
        w.substeps = 1
        let b = body(w, mass: 1e4, length: 4, angle: 0.5, velocity: 40 * Rot(0.5).rotate(Vec2(1, 0)))
        let id = w.flight.addPropeller(b, prop)
        w.step(1e-4)
        #expect(w.flight.forces(on: b).thrust == .zero && w.flight.throttle(id) == 0)
        w.flight.setThrottle(id, 0.5)
        w.step(1e-4)
        #expect((w.flight.forces(on: b).thrust - 500 * Rot(0.5).rotate(Vec2(1, 0))).length < 1)
        w.flight.air.wind = 40 * Rot(0.5).rotate(Vec2(1, 0)) // A tailwind as fast as the plane: like standing still.
        w.step(1e-4)
        #expect(abs(w.flight.forces(on: b).thrust.length - 1000) < 1)
    }

    /// Even on a body of a gram, a strong propeller never overshoots its top speed.
    @Test func aPropellerNeverPassesItsTopSpeed() {
        let w = airWorld(gravity: false)
        let b = body(w, mass: 0.001, length: 0.2)
        w.flight.setThrottle(w.flight.addPropeller(b, .init(staticThrust: 500, topSpeed: 30)), 1)
        var fastest: Float = 0
        run(w, seconds: 1) { _ in fastest = max(fastest, w.linearVelocity(b).x) }
        #expect(fastest <= 30.01 && w.linearVelocity(b).x > 29.9)
    }

    /// Off the center of mass it also turns the plane.
    @Test func thrustBelowTheCenterRaisesTheNose() {
        let w = airWorld(gravity: false)
        let b = body(w, mass: 10, length: 2)
        w.flight.setThrottle(w.flight.addPropeller(b, .init(position: Vec2(0, -0.5), staticThrust: 20, topSpeed: 50)), 1)
        run(w, seconds: 0.1)
        #expect(w.angularVelocity(b) > 0)
    }

    // MARK: Stiff cases

    /// One gram of paper, thrown far too fast and tumbling, comes to a calm glide.
    @Test(arguments: [Float(0), 1, 3])
    func aPaperPlaneStaysCalm(angle: Float) {
        let w = airWorld()
        let b = body(w, mass: 0.001, length: 0.15, at: Vec2(0, 500), angle: angle, velocity: Vec2(60, 0))
        let foil = Airfoil(aspectRatio: 1.5, stallAngle: 0.35, profileDrag: 0.04)
        w.flight.addWing(b, Wing(position: Vec2(0.005, 0), area: 0.012, airfoil: foil))
        w.flight.setDeflection(w.flight.addWing(b, Wing(position: Vec2(-0.06, 0), area: 0.004, airfoil: foil)), -0.1)
        var fastest: Float = 0, lateSpin: Float = 0
        run(w, seconds: 30) { i in
            fastest = max(fastest, w.linearVelocity(b).length)
            if i > 120 * 25 { lateSpin = max(lateSpin, abs(w.angularVelocity(b))) }
        }
        let v = w.linearVelocity(b)
        #expect(fastest < 61, "\(fastest)")
        #expect(lateSpin < 0.3 && v.y < 0 && v.length < 5, "\(v) \(lateSpin)")
    }

    /// At 1,000 m/s, the engine's speed limit, at any angle, light and heavy: finite, never faster
    /// than it began, and not spinning up.
    @Test(arguments: [Float(0.001), 1, 1000], [Float(0), 0.1, -0.5, 1.6, 3])
    func aThousandMetersPerSecond(mass: Float, angle: Float) {
        let w = airWorld(gravity: false)
        let size = max(0.15, min(4, mass))
        let b = body(w, mass: mass, length: size, angle: angle, velocity: Vec2(1000, 0))
        w.flight.addWing(b, Wing(position: Vec2(0.02 * size, 0), area: size * size))
        w.flight.addWing(b, Wing(position: Vec2(-size, 0), area: 0.2 * size * size))
        // The energy may never grow: wings only take.
        var last = w.kineticEnergy(), worst: Float = 0
        run(w, seconds: 5) { _ in
            let e = w.kineticEnergy()
            worst = max(worst, e / max(last, 1e-9)); last = max(e, 1e-6)
        }
        let v = w.linearVelocity(b), spin = w.angularVelocity(b)
        #expect(v.x.isFinite && v.y.isFinite && spin.isFinite)
        #expect(worst < 1.05, "energy grew by a factor of \(worst) in a step")
        #expect(v.length < 1000 && abs(spin) < 1, "\(v) \(spin)")
    }

    // MARK: The boring cases

    @Test func handlesAreSafeAndRemovalCleansUp() {
        let w = airWorld()
        let p = glider(w), prop = w.flight.addPropeller(p.body, .init(staticThrust: 10, topSpeed: 10))
        #expect(p.main != p.tail && w.flight.wing(p.main)?.area == 12)
        w.step(dt)
        #expect(w.flight.wingState(p.main).lift != .zero)
        w.flight.removeWing(p.main)
        #expect(w.flight.wing(p.main) == nil && w.flight.wingState(p.main) == .init() && w.flight.wing(p.tail) != nil)
        w.flight.removeWing(p.main)
        w.removeBody(p.body)
        #expect(w.flight.wing(p.tail) == nil && w.flight.deflection(p.tail) == 0 && w.flight.throttle(prop) == 0)
        w.flight.setDeflection(p.tail, 0.1); w.flight.setThrottle(prop, 1)
        w.step(dt)
        #expect(!w.flight.hasParts)
        // The body's slot is used again; the old handles do not reach the new tenant.
        let q = glider(w)
        w.flight.setDeflection(p.tail, 0.5)
        #expect(w.flight.deflection(q.tail) == -0.03 && w.flight.wingState(p.main) == .init())
        #expect(w.flight.addWing(p.body, Wing()) == .init(serial: 0))
        w.flight.removePropeller(prop); w.flight.removePropeller(.init(serial: 0))
    }

    /// A handle is good from the moment its part is added until the part or its body is removed.
    @Test func handlesSayWhetherTheyAreStillGood() {
        let w = airWorld()
        let a = body(w, mass: 10, length: 2), b = body(w, mass: 10, length: 2, at: Vec2(0, 5))
        let wing = w.flight.addWing(a, Wing(area: 1)), prop = w.flight.addPropeller(a, .init(staticThrust: 10, topSpeed: 10))
        let other = w.flight.addWing(b, Wing(area: 1)), otherProp = w.flight.addPropeller(b, .init(staticThrust: 10, topSpeed: 10))
        #expect(w.flight.isValid(wing) && w.flight.isValid(prop) && w.flight.isValid(other) && w.flight.isValid(otherProp))
        // Bad numbers add nothing, and the handle says so.
        #expect(!w.flight.isValid(w.flight.addWing(a, Wing(area: 0))))
        #expect(!w.flight.isValid(w.flight.addPropeller(a, .init(staticThrust: .nan, topSpeed: 10))))
        // Removing the part, or the body under it, ends the handle at once, before the next step.
        w.flight.removeWing(wing); w.flight.removePropeller(prop)
        #expect(!w.flight.isValid(wing) && !w.flight.isValid(prop))
        #expect(w.flight.isValid(other) && w.flight.isValid(otherProp))
        w.removeBody(b)
        #expect(!w.flight.isValid(other) && !w.flight.isValid(otherProp))
    }

    @Test func nonsenseIsRefusedOrTamed() {
        let w = airWorld()
        let b = body(w, mass: 1, length: 1, velocity: Vec2(10, 0))
        for bad: Float in [0, -1, .nan, .infinity] { w.flight.addWing(b, Wing(area: bad)) }
        w.flight.addWing(b, Wing(position: Vec2(.nan, 0)))
        w.flight.addWing(b, Wing(angle: .infinity))
        w.flight.addPropeller(b, .init(staticThrust: .nan, topSpeed: 10))
        w.flight.addPropeller(b, .init(staticThrust: 10, topSpeed: 0))
        #expect(!w.flight.hasParts)
        // Numbers of no real wing are brought back to where the formulas hold.
        let id = w.flight.addWing(b, Wing(area: 1, airfoil: Airfoil(aspectRatio: 0, stallAngle: .nan, zeroLiftAngle: 9, profileDrag: -1, efficiency: 0)))
        w.flight.setDeflection(id, .nan)
        #expect(w.flight.deflection(id) == 0)
        w.flight.setDeflection(id, 100)
        #expect(abs(w.flight.deflection(id) - .pi / 3) < 1e-6)
        run(w, seconds: 2)
        #expect(w.center(b).x.isFinite && w.center(b).y.isFinite && w.linearVelocity(b).length < 100)
        #expect(Airfoil().coefficients(at: .nan) == .init())
        // A massless shape: the engine gives the body 1 kg and no inertia.
        let c = w.addBody()
        w.addShape(c, .circle(radius: 1), ShapeDef(density: 0))
        w.flight.addWing(c, Wing(position: Vec2(-1, 0)))
        run(w, seconds: 1)
        #expect(w.center(c).y.isFinite)
    }

    @Test func switchingSomethingOnWakesASleepingPlane() {
        let w = airWorld()
        let ground = w.addBody(BodyDef(type: .fixed))
        w.addShape(ground, .box(width: 100, height: 1, center: Vec2(0, -0.5)))
        let b = body(w, mass: 10, length: 2, at: Vec2(0, 0.12))
        let wing = w.flight.addWing(b, Wing(area: 1)), prop = w.flight.addPropeller(b, .init(staticThrust: 100, topSpeed: 20))
        run(w, seconds: 3)
        #expect(!w.isAwake(b))
        w.flight.setDeflection(wing, 0); w.flight.setThrottle(prop, 0)
        #expect(!w.isAwake(b), "setting the same value again is no change")
        w.flight.setThrottle(prop, 1)
        #expect(w.isAwake(b))
        run(w, seconds: 1)
        #expect(w.center(b).x > 0.5)
        w.flight.setThrottle(prop, 0)
        run(w, seconds: 5)
        #expect(!w.isAwake(b))
        w.flight.setDeflection(wing, 0.2)
        #expect(w.isAwake(b))
    }

    /// Wings in the world leave bodies without them exactly as they were, and runs repeat exactly.
    @Test func otherBodiesAndRepeatRunsAreUntouched() {
        func fly(withPlane: Bool) -> (Transform, Transform) {
            let w = airWorld()
            let loose = body(w, mass: 2, length: 1, at: Vec2(0, 900), angle: 0.3, velocity: Vec2(3, 1))
            let p = withPlane ? glider(w) : nil
            run(w, seconds: 5)
            return (w.transform(loose), p.map { w.transform($0.body) } ?? .identity)
        }
        let a = fly(withPlane: true), b = fly(withPlane: true), c = fly(withPlane: false)
        #expect(a.0 == b.0 && a.1 == b.1 && a.0 == c.0)
    }
}
