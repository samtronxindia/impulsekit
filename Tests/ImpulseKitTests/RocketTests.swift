import Testing
@testable import ImpulseKit

/// Rocket engines, fuel, stages and orbits, against theory.
struct RocketTests {
    let dt: Float = 1 / 60
    let g: Float = 9.81

    /// Empty space, or a place with gravity and no ground.
    private func space(gravity: Vec2 = .zero) -> World {
        let w = World()
        w.gravity = gravity
        return w
    }

    /// A rocket 1 m wide and 4 m tall that points up, weighs `dry` kg without fuel, and has its engine at the tail.
    private func rocket(_ w: World, at p: Vec2 = .zero, angle: Float = 0, dry: Float = 100, fuel: Float = 100,
                        thrust: Float = 2000, exhaust: Float = 50, gimbal: Float = 0.2, fuelAt: Vec2? = nil) -> (body: BodyID, engine: Flight.ThrusterID) {
        let b = w.addBody(BodyDef(position: p, angle: angle))
        w.addShape(b, .box(width: 1, height: 4), ShapeDef(density: dry / 4))
        w.flight.setFuel(b, fuel, at: fuelAt)
        let t = w.flight.addThruster(b, Flight.Thruster(position: Vec2(0, -2), maxThrust: thrust, exhaustSpeed: exhaust, maxGimbal: gimbal))
        return (b, t)
    }

    // MARK: The rocket equation

    /// Δv = vₑ·ln(m₀/m₁), however hard the engine burns. The burn takes m·vₑ/F seconds.
    @Test(arguments: [Float(1), 0.4])
    func aBurnGivesTheRocketEquationsSpeed(throttle: Float) {
        let w = space(), r = rocket(w)
        w.flight.setThrottle(r.engine, throttle)
        var steps = 0
        while w.flight.fuel(r.body) > 0 && steps < 6000 { w.step(dt); steps += 1 }
        let expected = 50 * Float(0.6931472)
        #expect(abs(w.linearVelocity(r.body).y - expected) < 0.01 * expected, "\(w.linearVelocity(r.body)) \(expected)")
        #expect(abs(w.linearVelocity(r.body).x) < 1e-3 && abs(w.angularVelocity(r.body)) < 1e-4)
        let time: Float = 100 * 50 / (2000 * throttle)
        #expect(abs(Float(steps) * dt - time) < 0.01 * time + dt, "\(Float(steps) * dt) \(time)")
        #expect(abs(Flight.deltaV(exhaustSpeed: 50, fullMass: 200, emptyMass: 100) - expected) < 1e-3)
    }

    /// The rocket's momentum and that of all the exhaust thrown out cancel, if both started at rest.
    /// The exhaust leaves at the rocket's own velocity minus vₑ.
    @Test func rocketAndExhaustShareTheMomentum() {
        let w = space(), r = rocket(w)
        w.flight.setThrottle(r.engine, 1)
        var exhaust: Float = 0
        for _ in 0..<120 {
            let before = w.linearVelocity(r.body).y, fuel = w.flight.fuel(r.body)
            w.step(dt)
            let after = w.linearVelocity(r.body).y
            exhaust += (fuel - w.flight.fuel(r.body)) * (0.5 * (before + after) - 50)
        }
        let own = w.mass(r.body) * w.linearVelocity(r.body).y
        #expect(own > 1000 && abs(own + exhaust) < 0.005 * own, "\(own) \(exhaust)")
    }

    /// A mass that falls as fuel burns: thrust F for t seconds takes F·t/vₑ kilograms.
    @Test func fuelCountsTowardTheMassAndBurnsAway() {
        let w = space(), r = rocket(w)
        #expect(abs(w.mass(r.body) - 200) < 1e-3)
        // Spread evenly, twice the mass has twice the inertia: m(1² + 4²)/12.
        #expect(abs(w.inertia(r.body) - 200 * 17 / 12) < 0.1)
        w.flight.setThrottle(r.engine, 0.5)
        for _ in 0..<60 { w.step(dt) }
        #expect(abs(w.flight.fuel(r.body) - 80) < 0.1, "\(w.flight.fuel(r.body))")
        #expect(abs(w.mass(r.body) - 100 - w.flight.fuel(r.body)) < 1e-3)
        #expect(abs(w.inertia(r.body) - w.mass(r.body) * 17 / 12) < 0.1)
        w.flight.setThrottle(r.engine, 0)
        let v = w.linearVelocity(r.body), fuel = w.flight.fuel(r.body)
        for _ in 0..<60 { w.step(dt) }
        #expect(w.linearVelocity(r.body) == v && w.flight.fuel(r.body) == fuel)
    }

    @Test func anEmptyTankGivesNoThrust() {
        let w = space(), r = rocket(w, fuel: 0)
        w.flight.setThrottle(r.engine, 1)
        for _ in 0..<30 { w.step(dt) }
        #expect(w.linearVelocity(r.body) == .zero && w.flight.thrust(r.engine) == .zero && w.flight.forces(on: r.body).thrust == .zero)
        // Refuelled, the same engine works.
        w.flight.setFuel(r.body, 50)
        w.step(dt)
        #expect(w.linearVelocity(r.body).y > 0 && abs(w.flight.thrust(r.engine).y - 2000) < 1)
        // One that needs no fuel works with an empty tank, and burns none.
        let free = w.addBody(BodyDef(position: Vec2(20, 0)))
        w.addShape(free, .circle(radius: 0.5))
        let t = w.flight.addThruster(free, Flight.Thruster(maxThrust: 10))
        w.flight.setThrottle(t, 1)
        for _ in 0..<60 { w.step(dt) }
        #expect(abs(w.linearVelocity(free).y - 10 / w.mass(free)) < 0.01 * 10 / w.mass(free))
    }

    // MARK: Fuel and balance

    /// 100 kg of fuel 1 m below the middle of a 100 kg rocket: the balance sits 0.5 m below it and
    /// the inertia grows by ½·100·1². Burning moves the balance back up; the body itself does not jump.
    @Test func fuelAtAPointShiftsTheBalance() {
        let w = space(), r = rocket(w, at: Vec2(300, 400), fuelAt: Vec2(0, -1))
        #expect((w.center(r.body) - Vec2(300, 399.5)).length < 1e-3)
        #expect(abs(w.inertia(r.body) - (100 * 17 / 12 + 50)) < 0.1)
        w.flight.setThrottle(r.engine, 1)
        var last = w.transform(r.body).p.y
        for _ in 0..<180 {
            w.step(dt)
            let y = w.transform(r.body).p.y, moved = y - last, v = w.linearVelocity(r.body).y
            #expect(abs(moved - v * dt) < 0.02 * v * dt + 2e-3, "\(moved) \(v * dt)")
            last = y
        }
        #expect(w.flight.fuel(r.body) == 0)
        #expect((w.center(r.body) - w.transform(r.body).p).length < 2e-3)
        #expect(abs(w.transform(r.body).p.x - 300) < 1e-3)
        #expect(abs(w.linearVelocity(r.body).y - 50 * 0.6931472) < 0.35)
    }

    /// Fuel put in or taken out of a tumbling body leaves the velocity of every point as it was.
    @Test func fillingATankDoesNotChangeTheMotion() {
        let w = space(), r = rocket(w, fuel: 0)
        w.setLinearVelocity(r.body, Vec2(5, 1)); w.setAngularVelocity(r.body, 2)
        func tip() -> Vec2 { w.linearVelocity(r.body) + cross(w.angularVelocity(r.body), Vec2(0, 2) - w.center(r.body)) }
        let before = tip()
        w.flight.setFuel(r.body, 300, at: Vec2(0, -1.5))
        #expect((tip() - before).length < 1e-4 && w.angularVelocity(r.body) == 2)
        #expect((w.transform(r.body).p).length < 1e-5)
    }

    // MARK: Thrust and steering

    /// Thrust equal to weight neither lifts nor sinks. The mass must not change for that, so this
    /// engine burns nothing.
    @Test func thrustEqualToWeightHovers() {
        let w = space(gravity: Vec2(0, -g)), r = rocket(w, thrust: 200 * g * 2, exhaust: .infinity)
        w.flight.setThrottle(r.engine, 0.5)
        for _ in 0..<300 { w.step(dt) }
        #expect(w.center(r.body).length < 0.01 && w.linearVelocity(r.body).length < 0.01)
        let f = w.flight.forces(on: r.body)
        #expect(f.total.length < 0.01 * f.gravity.length && f.drag == .zero && f.lift == .zero)
    }

    /// A push to the right of the center of mass turns the body counterclockwise, at F·d/I.
    @Test func offCenterThrustTurnsTheBody() {
        let w = space(), b = w.addBody()
        w.addShape(b, .box(width: 2, height: 2), ShapeDef(density: 10))
        let t = w.flight.addThruster(b, Flight.Thruster(position: Vec2(0.5, -1), maxThrust: 10))
        w.flight.setThrottle(t, 1)
        for _ in 0..<30 { w.step(dt) }
        let expected = 10 * 0.5 / w.inertia(b) * 0.5
        #expect(abs(w.angularVelocity(b) - expected) < 0.02 * expected, "\(w.angularVelocity(b)) \(expected)")
    }

    /// The engine at the tail tilted by a: torque F·sin(a)·2 m, nose the other way.
    @Test func gimbalSteers() {
        let w = space(), left = rocket(w), right = rocket(w, at: Vec2(10, 0))
        w.flight.setGimbal(left.engine, -0.1); w.flight.setGimbal(right.engine, 5)
        #expect(w.flight.gimbal(left.engine) == -0.1 && w.flight.gimbal(right.engine) == 0.2)
        w.flight.setThrottle(left.engine, 1); w.flight.setThrottle(right.engine, 1)
        w.step(dt)
        let expected = 2000 * 0.0998334 * 2 / (Float(200) * 17 / 12) * dt
        #expect(abs(w.angularVelocity(left.body) - expected) < 0.02 * expected, "\(w.angularVelocity(left.body)) \(expected)")
        #expect(w.angularVelocity(right.body) < -expected)
        // Tilted, it also pushes sideways.
        #expect(w.linearVelocity(left.body).x > 0 && w.linearVelocity(right.body).x < 0)
    }

    @Test func thrustPointsWhereTheBodyPoints() {
        let w = space(), r = rocket(w, angle: .pi / 2)
        w.flight.setThrottle(r.engine, 1)
        w.step(dt)
        #expect((w.flight.thrust(r.engine) - Vec2(-2000, 0)).length < 5)
        #expect(w.flight.forces(on: r.body).thrust == w.flight.thrust(r.engine))
    }

    // MARK: Handles, removal, nonsense

    @Test func staleHandlesAreHarmless() {
        let w = space(), r = rocket(w)
        w.flight.setThrottle(r.engine, 7)
        #expect(w.flight.throttle(r.engine) == 1 && w.flight.isValid(r.engine))
        w.flight.setThrottle(r.engine, .nan)
        #expect(w.flight.throttle(r.engine) == 1)
        w.removeBody(r.body)
        #expect(!w.flight.isValid(r.engine) && w.flight.throttle(r.engine) == 0 && w.flight.fuel(r.body) == 0)
        w.flight.setThrottle(r.engine, 1); w.flight.setGimbal(r.engine, 1); w.flight.setFuel(r.body, 10)
        w.step(dt)
        #expect(!w.flight.hasParts && w.flight.thrust(r.engine) == .zero)
        // The next body takes the same slot, but neither the engine nor the fuel.
        let next = w.addBody()
        w.addShape(next, .circle(radius: 1))
        w.step(dt)
        #expect(w.flight.fuel(next) == 0 && w.linearVelocity(next) == .zero && w.flight.addThruster(r.body, Flight.Thruster(maxThrust: 1)).serial == 0)

        let again = rocket(w, at: Vec2(9, 0))
        w.flight.removeThruster(again.engine)
        w.flight.setThrottle(again.engine, 1)
        w.step(dt)
        #expect(w.linearVelocity(again.body) == .zero && !w.flight.hasParts)
    }

    @Test func nonsenseIsRefused() {
        let w = space(), b = w.addBody()
        w.addShape(b, .circle(radius: 0.5))
        let bad = [Flight.Thruster(maxThrust: .nan), Flight.Thruster(maxThrust: -5), Flight.Thruster(maxThrust: .infinity),
                   Flight.Thruster(direction: .zero, maxThrust: 1), Flight.Thruster(maxThrust: 1, exhaustSpeed: 0),
                   Flight.Thruster(maxThrust: 1, exhaustSpeed: .nan), Flight.Thruster(position: Vec2(.nan, 0), maxThrust: 1)]
        for t in bad { #expect(!w.flight.isValid(w.flight.addThruster(b, t))) }
        #expect(!w.flight.hasParts)
        let mass = w.mass(b)
        w.flight.setFuel(b, .nan); w.flight.setFuel(b, 5, at: Vec2(.infinity, 0)); w.flight.setFuel(b, -3)
        #expect(w.mass(b) == mass && w.flight.fuel(b) == 0)
        #expect(Flight.deltaV(exhaustSpeed: 50, fullMass: 1, emptyMass: 0) == 0 && Flight.deltaV(exhaustSpeed: 50, fullMass: 1, emptyMass: 2) == 0)
        // A body with fuel and no shapes is 1 kg plus the fuel. A fixed one has no mass, with or without fuel.
        let bare = w.addBody(BodyDef(position: Vec2(50, 0))), wall = w.addBody(BodyDef(type: .fixed, position: Vec2(90, 0)))
        w.flight.setFuel(bare, 4); w.flight.setFuel(wall, 4)
        #expect(w.mass(bare) == 5 && w.mass(wall) == 0)
        w.setType(wall, .dynamic)
        #expect(w.mass(wall) == 5)
    }

    /// An absurd engine on a feather runs into the engine's speed limit and stays finite, also at
    /// 1,000 m/s and off center.
    @Test func hugeThrustOnAFeatherStaysFinite() {
        let w = space()
        w.flight.air = .earth
        var def = BodyDef()
        def.linearVelocity = Vec2(1000, 0)
        let b = w.addBody(def)
        w.addShape(b, .box(width: 0.1, height: 0.1), ShapeDef(density: 0.001))
        w.flight.setFuel(b, 0.001, at: Vec2(0, -0.04))
        w.flight.setDrag(b, area: 0.01, center: Vec2(0, -0.05))
        let t = w.flight.addThruster(b, Flight.Thruster(position: Vec2(0.03, -0.05), maxThrust: 3e38, exhaustSpeed: 3000))
        let forever = w.flight.addThruster(b, Flight.Thruster(position: Vec2(0.03, -0.05), maxThrust: 1e30))
        w.flight.setThrottle(t, 1); w.flight.setThrottle(forever, 1)
        for _ in 0..<120 {
            w.step(dt)
            let v = w.linearVelocity(b), p = w.center(b)
            #expect(v.length <= 2100 && p.x.isFinite && p.y.isFinite && w.angularVelocity(b).isFinite)
        }
        #expect(w.flight.fuel(b) == 0)
    }

    // MARK: Nothing attached, nothing changed

    /// With an engine that is off, or removed again, a tumbling pile falls bit for bit as without one.
    @Test func anIdleEngineChangesNothing() {
        var ends: [[Transform]] = []
        for k in 0..<3 {
            let w = World(), ground = w.addBody(BodyDef(type: .fixed))
            w.addShape(ground, .box(width: 100, height: 1, center: Vec2(0, -0.5)))
            let boxes = (0..<6).map { i in
                let b = w.addBody(BodyDef(position: Vec2(0.2 * Float(i % 2), 1 + 1.2 * Float(i)), angle: 0.2 * Float(i)))
                w.addShape(b, .box(width: 1, height: 0.7), ShapeDef(density: 3, restitution: 0.2))
                return b
            }
            if k > 0 {
                let t = w.flight.addThruster(boxes[2], Flight.Thruster(maxThrust: 100, exhaustSpeed: 10))
                if k == 2 { w.flight.setThrottle(t, 1) } // Lit, but there is no fuel.
            }
            for _ in 0..<240 { w.step(dt) }
            ends.append(boxes.map { w.transform($0) })
        }
        #expect(ends[0] == ends[1] && ends[0] == ends[2])
    }

    // MARK: Sleeping and standing

    /// On the pad the rocket falls asleep. Lighting the engine wakes it, and a push weaker than the
    /// weight keeps burning fuel until the rocket is light enough to leave.
    @Test func lightingTheEngineWakesTheRocket() {
        let w = World(), ground = w.addBody(BodyDef(type: .fixed))
        w.addShape(ground, .box(width: 100, height: 1, center: Vec2(0, -0.5)))
        let r = rocket(w, at: Vec2(0, 2), thrust: 1500)
        for _ in 0..<120 { w.step(dt) }
        #expect(!w.isAwake(r.body))
        w.flight.setThrottle(r.engine, 1)
        #expect(w.isAwake(r.body))
        // 1500 N lifts 153 kg, which it weighs once 47 kg are gone: after 47·50/1500 = 1.57 s.
        var liftOff: Float = 0
        for i in 1...240 where liftOff == 0 {
            w.step(dt)
            if w.center(r.body).y > 2.01 { liftOff = Float(i) * dt }
        }
        #expect(liftOff > 1.5 && liftOff < 2, "\(liftOff)")
    }

    // MARK: Stages

    /// Two stages welded end to end, `dry` kg each without fuel. Lower first.
    private func twoStages(_ w: World, dry: Float, fuel: Float) -> (stages: [(body: BodyID, engine: Flight.ThrusterID)], weld: JointID) {
        let lower = rocket(w, dry: dry, fuel: fuel), upper = rocket(w, at: Vec2(0, 4.1), dry: dry, fuel: fuel)
        let weld = w.addJoint(.weld(w, lower.body, upper.body, at: Vec2(0, 2.05)))
        return ([lower, upper], weld)
    }

    /// Two stages of 50 + 100 kg against one of 100 + 200 kg, the same engines, the same fuel and the
    /// same 20 kg of payload. In theory vₑ·(ln(320/220) + ln(170/70)) against vₑ·ln(320/120).
    @Test func stagesReachMoreSpeed() {
        let payload: Float = 20, w = space(), two = twoStages(w, dry: 50, fuel: 100)
        w.addShape(two.stages[1].body, .box(width: 1, height: 1, center: Vec2(0, 2.5)), ShapeDef(density: payload))
        w.flight.setThrottle(two.stages[0].engine, 1)
        while w.flight.fuel(two.stages[0].body) > 0 { w.step(dt) }
        // The weld holds: both move together, in line.
        #expect((w.linearVelocity(two.stages[0].body) - w.linearVelocity(two.stages[1].body)).length < 0.02)
        #expect(abs((w.transform(two.stages[1].body).p - w.transform(two.stages[0].body).p).length - 4.1) < 0.02)
        let first = w.linearVelocity(two.stages[1].body).y
        w.removeJoint(two.weld)
        w.flight.setThrottle(two.stages[1].engine, 1)
        while w.flight.fuel(two.stages[1].body) > 0 { w.step(dt) }
        let staged = w.linearVelocity(two.stages[1].body).y
        // Removing the weld lets go: the empty stage keeps its speed and stays behind.
        #expect(abs(w.linearVelocity(two.stages[0].body).y - first) < 0.05)
        #expect(w.center(two.stages[1].body).y > w.center(two.stages[0].body).y + 10)

        let single = rocket(w, at: Vec2(30, 0), dry: 100 + payload, fuel: 200)
        w.flight.setThrottle(single.engine, 1)
        while w.flight.fuel(single.body) > 0 { w.step(dt) }
        let whole = w.linearVelocity(single.body).y
        let stagedTheory = Flight.deltaV(exhaustSpeed: 50, fullMass: 320, emptyMass: 220) + Flight.deltaV(exhaustSpeed: 50, fullMass: 170, emptyMass: 70)
        let wholeTheory = Flight.deltaV(exhaustSpeed: 50, fullMass: 320, emptyMass: 120)
        #expect(abs(staged - stagedTheory) < 0.01 * stagedTheory, "\(staged) \(stagedTheory)")
        #expect(abs(whole - wholeTheory) < 0.01 * wholeTheory, "\(whole) \(wholeTheory)")
        #expect(staged > whole * 1.2)
    }

    // MARK: Orbits: the math

    private let planet = Flight.Planet(center: Vec2(20, -30), radius: 100, surfaceGravity: 9.81)

    @Test func aCircleHasNoEccentricity() {
        let v = Flight.Orbit.circularSpeed(around: planet, height: 60)
        #expect(abs(v - (planet.mu / 160).squareRoot()) < 1e-3)
        for turn in [Float(1), -1] {
            let o = Flight.Orbit(around: planet, position: planet.center + Vec2(0, 160), velocity: Vec2(-turn * v, 0))
            #expect(o.eccentricity < 1e-4 && o.isClosed && !o.hitsGround)
            #expect(abs(o.semiMajorAxis - 160) < 0.02 && abs(o.periapsisHeight - 60) < 0.05 && abs(o.apoapsisHeight - 60) < 0.05)
            #expect(abs(o.period - planet.period(atRadius: 160)) < 0.01)
            #expect(o.angularMomentum * turn > 0)
            #expect(o.points(64).allSatisfy { abs(($0 - planet.center).length - 160) < 0.05 })
        }
    }

    /// From the lowest point at r with speed v, the highest is at r·x/(2 − x), where x = r·v²/μ.
    @Test func theEllipseFollowsFromItsLowestPoint() {
        let r: Float = 130, v = 1.2 * planet.circularSpeed(atRadius: r)
        let o = Flight.Orbit(around: planet, position: planet.center + Vec2(r, 0), velocity: Vec2(0, v)), top = r * 1.44 / 0.56
        #expect(abs(o.eccentricity - 0.44) < 1e-3)
        #expect(abs(o.periapsis - r) < 0.05 && abs(o.apoapsis - top) < 0.3, "\(o.periapsis) \(o.apoapsis) \(top)")
        #expect((o.periapsisPoint - planet.center - Vec2(r, 0)).length < 0.1)
        #expect((o.apoapsisPoint! - planet.center - Vec2(-top, 0)).length < 0.4)
        #expect(abs(o.timeToApoapsis - o.period / 2) < 0.02)
        #expect(o.timeToPeriapsis < 0.02 || o.period - o.timeToPeriapsis < 0.02)
        // Every point of the drawing is on the ellipse: its distances to the two foci add up to 2a.
        let other = planet.center + Vec2(-top + r, 0)
        #expect(o.points(50).allSatisfy { abs(($0 - planet.center).length + ($0 - other).length - 2 * o.semiMajorAxis) < 0.3 })
    }

    /// Above √(2μ/r) it never comes back. Just below, it does.
    @Test func escapeSpeedOpensTheOrbit() {
        let r: Float = 120, escape = planet.escapeSpeed(atRadius: r), p = planet.center + Vec2(0, r)
        let below = Flight.Orbit(around: planet, position: p, velocity: Vec2(0.99 * escape, 0))
        #expect(below.isClosed && below.apoapsis > 40 * r && below.apoapsis.isFinite)
        let above = Flight.Orbit(around: planet, position: p, velocity: Vec2(1.05 * escape, 0))
        #expect(!above.isClosed && above.eccentricity > 1 && above.apoapsis == .infinity && above.period == .infinity)
        #expect(above.apoapsisPoint == nil && above.timeToApoapsis == .infinity && !above.hitsGround)
        #expect(abs(above.periapsis - r) < 0.1)
        let ahead = above.points(40, maxRadius: 900)
        #expect((ahead[0] - p).length < 0.5 && abs((ahead[39] - planet.center).length - 900) < 5)
        #expect(ahead.allSatisfy { $0.x >= planet.center.x - 0.5 })
    }

    /// Straight up is the thinnest ellipse there is, with the planet's center at its end. Energy gives
    /// the top: v²/2 = μ/R − μ/r.
    @Test func straightUpIsAnOrbitThroughTheCenter() {
        let start = planet.center + Vec2(0, 100), v: Float = 30
        let o = Flight.Orbit(around: planet, position: start, velocity: Vec2(0, v))
        let top = 1 / (1 / Float(100) - v * v / (2 * planet.mu))
        #expect(o.isClosed && o.hitsGround && abs(o.eccentricity - 1) < 1e-4)
        #expect(abs(o.apoapsis - top) < 0.1 && abs(o.periapsis) < 0.01, "\(o.apoapsis) \(top)")
        #expect((o.apoapsisPoint! - planet.center - Vec2(0, top)).length < 0.2)
        // On the pad: at rest, and already at its highest.
        let rest = Flight.Orbit(around: planet, position: start, velocity: .zero)
        #expect(rest.hitsGround && abs(rest.apoapsisHeight) < 0.01 && rest.timeToApoapsis < 0.01)
        // Faster than escape and straight up: never back.
        let gone = Flight.Orbit(around: planet, position: start, velocity: Vec2(0, 60))
        #expect(!gone.isClosed && !gone.hitsGround && gone.points(10).last!.y > 900)
        #expect(Flight.Orbit(around: planet, position: start + Vec2(0, 50), velocity: Vec2(0, -90)).hitsGround)
    }

    @Test func orbitToleratesNonsense() {
        let inCenter = Flight.Orbit(around: planet, position: planet.center, velocity: .zero)
        #expect(inCenter.points(8).allSatisfy { $0.x.isFinite && $0.y.isFinite })
        #expect(Flight.Orbit(around: planet, position: Vec2(.nan, 0), velocity: .zero).points().isEmpty)
        #expect(inCenter.points(0).isEmpty && inCenter.points(1).isEmpty)
        let noPull = Flight.Orbit(around: Flight.Planet(radius: 10, surfaceGravity: 0), position: Vec2(20, 0), velocity: Vec2(0, 1))
        #expect(!noPull.isClosed && noPull.points(8).allSatisfy { $0.x.isFinite && $0.y.isFinite })
        let same = Flight.Orbit.transfer(around: planet, fromHeight: 50, toHeight: 50)
        #expect(same.deltaV < 1e-3)
    }

    // MARK: Orbits: the math against the simulation

    private func orbiter(at p: Vec2, velocity: Vec2) -> (world: World, body: BodyID) {
        let w = space()
        w.flight.planets = [planet]
        var def = BodyDef(position: p)
        def.linearVelocity = velocity
        let b = w.addBody(def)
        w.addShape(b, .circle(radius: 0.5))
        return (w, b)
    }

    /// Somewhere on an ellipse, neither at the top nor the bottom: the simulation reaches the predicted
    /// heights, at the predicted times, and is back after the predicted period.
    @Test func theSimulationReachesThePredictedHeights() {
        let start = planet.center + Vec2(90, 110), v = Vec2(-28, 14)
        let (w, b) = orbiter(at: start, velocity: v), o = Flight.Orbit(around: planet, position: start, velocity: v)
        #expect(o.isClosed && !o.hitsGround && o.eccentricity > 0.1, "\(o.eccentricity)")
        var low: (r: Float, t: Float) = (.infinity, 0), high: (r: Float, t: Float) = (0, 0)
        let steps = Int((o.period / dt).rounded())
        for i in 1...steps {
            w.step(dt)
            let r = (w.center(b) - planet.center).length
            if r < low.r { low = (r, Float(i) * dt) }
            if r > high.r { high = (r, Float(i) * dt) }
        }
        #expect(abs(low.r - o.periapsis) < 0.005 * o.periapsis, "\(low) \(o.periapsis)")
        #expect(abs(high.r - o.apoapsis) < 0.005 * o.apoapsis, "\(high) \(o.apoapsis)")
        #expect(abs(low.t - o.timeToPeriapsis) < 0.02 * o.period && abs(high.t - o.timeToApoapsis) < 0.02 * o.period, "\(low.t) \(o.timeToPeriapsis) \(high.t) \(o.timeToApoapsis)")
        #expect((w.center(b) - start).length < 0.01 * o.semiMajorAxis, "\(w.center(b)) \(start)")
        // Coasting changes neither the energy nor the angular momentum.
        let after = Flight.Orbit(around: planet, position: w.center(b), velocity: w.linearVelocity(b))
        #expect(abs(after.energy - o.energy) < 0.005 * abs(o.energy) && abs(after.angularMomentum - o.angularMomentum) < 0.001 * o.angularMomentum)
    }

    /// T² grows as a³: an orbit four times as wide takes eight times as long.
    @Test func keplersThirdLaw() {
        var periods: [Float] = []
        for r in [Float(120), 480] {
            let (w, b) = orbiter(at: planet.center + Vec2(r, 0), velocity: Vec2(0, planet.circularSpeed(atRadius: r)))
            // Time until it crosses the starting line again, going up.
            var t: Float = 0, last: Float = 0
            while t < 400 {
                w.step(dt); t += dt
                let y = w.center(b).y - planet.center.y
                if last < 0 && y >= 0 { t -= dt * y / (y - last); break }
                last = y
            }
            #expect(abs(t - planet.period(atRadius: r)) < 0.01 * t, "\(t) \(planet.period(atRadius: r))")
            periods.append(t)
        }
        #expect(abs(periods[1] / periods[0] - 8) < 0.1, "\(periods)")
    }

    /// The two burns, given as instant changes of speed, take a body from one circle to the other, up and down.
    @Test(arguments: [[Float(40), 150], [150, 40]])
    func hohmannTransferArrives(heights: [Float]) {
        let plan = Flight.Orbit.transfer(around: planet, fromHeight: heights[0], toHeight: heights[1])
        #expect((plan.firstBurn > 0) == (heights[1] > heights[0]) && (plan.secondBurn > 0) == (plan.firstBurn > 0))
        let r = planet.radius + heights[0], goal = planet.radius + heights[1]
        let (w, b) = orbiter(at: planet.center + Vec2(r, 0), velocity: Vec2(0, planet.circularSpeed(atRadius: r) + plan.firstBurn))
        for _ in 0..<Int((plan.duration / dt).rounded()) { w.step(dt) }
        let there = w.center(b) - planet.center
        #expect(abs(there.length - goal) < 0.01 * goal && there.x < -0.99 * goal, "\(there) \(goal)")
        w.setLinearVelocity(b, w.linearVelocity(b) + plan.secondBurn * w.linearVelocity(b).normalized)
        let o = Flight.Orbit(around: planet, position: w.center(b), velocity: w.linearVelocity(b))
        #expect(o.eccentricity < 0.01 && abs(o.semiMajorAxis - goal) < 0.01 * goal, "\(o.eccentricity) \(o.semiMajorAxis)")
    }
}
