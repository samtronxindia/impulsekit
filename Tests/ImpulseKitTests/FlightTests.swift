import Testing
@testable import ImpulseKit

/// The core of flight against theory: air, planets and predicted paths. Drag, wings and thrusters
/// have test files of their own.
struct FlightTests {
    let dt: Float = 1 / 60
    let g: Float = 9.81

    private func worldWithGround() -> World {
        let w = World(), ground = w.addBody(BodyDef(type: .fixed))
        w.addShape(ground, .box(width: 200, height: 1, center: Vec2(0, -0.5)))
        return w
    }

    // MARK: Air

    @Test func airThinsWithHeight() {
        var air = Air(density: 1.2, scaleHeight: 100)
        #expect(abs(air.density(atAltitude: 100) - 1.2 / 2.7182817) < 1e-4)
        #expect(air.density(atAltitude: -50) == 1.2)
        air.scaleHeight = 0
        #expect(air.density(atAltitude: 1e6) == 1.2)
        #expect(Air.vacuum.density(atAltitude: 0) == 0)
    }

    /// With h·k·s = 500 the explicit formula would send the body backwards at 499 times its speed.
    @Test func dragSlowsButNeverReverses() {
        let still = airDragged(Vec2(10, 0), wind: .zero, k: 3000, h: dt)
        #expect(still.x > 0 && still.x < 10 && still.y == 0)
        let headwind = airDragged(Vec2(10, 0), wind: Vec2(-5, 0), k: 3000, h: dt)
        #expect(headwind.x > -5 && headwind.x < 10)
        // Moving with the air, or without air, nothing changes.
        #expect(airDragged(Vec2(3, 4), wind: Vec2(3, 4), k: 5, h: dt) == Vec2(3, 4))
        #expect(airDragged(Vec2(3, 4), wind: .zero, k: 0, h: dt) == Vec2(3, 4))
    }

    /// Weight equals drag at √(g/k).
    @Test(arguments: [Float(0.02), 0.5, 40])
    func fallSettlesAtTerminalSpeed(k: Float) {
        let h = dt / 4
        var v = Vec2.zero
        for _ in 0..<(240 * 60) {
            v = airDragged(v, wind: .zero, k: k, h: h)
            v.y -= g * h
        }
        let terminal = (g / k).squareRoot()
        #expect(abs(-v.y - terminal) < 0.02 * terminal + g * h)
    }

    // MARK: Planets

    @Test func planetPullsWithTheInverseSquare() {
        let p = Flight.Planet(center: Vec2(10, 0), radius: 50, surfaceGravity: g)
        #expect((p.gravity(at: Vec2(10, 50)) - Vec2(0, -g)).length < 1e-3)
        #expect((p.gravity(at: Vec2(110, 0)) - Vec2(-g / 4, 0)).length < 1e-3)
        // Inside, in proportion to the distance from the center.
        #expect((p.gravity(at: Vec2(10, -25)) - Vec2(0, g / 2)).length < 1e-3)
        #expect(p.gravity(at: p.center) == .zero)
        #expect(abs(p.altitude(at: Vec2(10, 80)) - 30) < 1e-4)
        #expect(abs(p.escapeSpeed(atRadius: 80) - Float(2).squareRoot() * p.circularSpeed(atRadius: 80)) < 1e-3)
    }

    /// At √(μ/r) sideways, a body stays at distance r and is back where it began after 2π·√(r³/μ).
    @Test func circularOrbitKeepsItsRadius() {
        let w = World()
        w.gravity = .zero
        let planet = Flight.Planet(radius: 50, surfaceGravity: g)
        w.flight.planets = [planet]
        let r: Float = 80
        var def = BodyDef(position: Vec2(r, 0))
        def.linearVelocity = Vec2(0, planet.circularSpeed(atRadius: r))
        let b = w.addBody(def)
        w.addShape(b, .circle(radius: 0.5))
        var low = r, high = r
        for _ in 0..<Int((planet.period(atRadius: r) / dt).rounded()) {
            w.step(dt)
            let d = w.center(b).length
            low = min(low, d); high = max(high, d)
        }
        #expect(high - low < 0.01 * r, "\(low)...\(high)")
        #expect((w.center(b) - Vec2(r, 0)).length < 0.02 * r, "\(w.center(b))")
    }

    @Test func altitudeAndUpFollowTheGround() {
        let w = World()
        #expect(w.flight.altitude(at: Vec2(7, 3)) == 3)
        #expect(w.flight.up(at: Vec2(7, 3)) == Vec2(0, 1))
        w.flight.groundLevel = -2
        #expect(w.flight.altitude(at: Vec2(7, 3)) == 5)
        w.gravity = .zero
        #expect(w.flight.up(at: .zero) == Vec2(0, 1))

        w.flight.planets = [Flight.Planet(center: .zero, radius: 10), Flight.Planet(center: Vec2(100, 0), radius: 20)]
        #expect(abs(w.flight.altitude(at: Vec2(-15, 0)) - 5) < 1e-4)
        #expect((w.flight.up(at: Vec2(-15, 0)) - Vec2(-1, 0)).length < 1e-5)
        // Nearer to the second planet's ground, though farther from its center.
        #expect(abs(w.flight.altitude(at: Vec2(75, 0)) - 5) < 1e-4)
        #expect((w.flight.up(at: Vec2(75, 0)) - Vec2(-1, 0)).length < 1e-5)

        w.flight.air = Air(density: 1, scaleHeight: 5)
        #expect(abs(w.flight.airDensity(at: Vec2(-15, 0)) - 0.36787945) < 1e-4)
    }

    @Test func gravityAddsPlanetsToTheWorlds() {
        let w = World()
        w.flight.planets = [Flight.Planet(center: Vec2(0, -50), radius: 50, surfaceGravity: 3)]
        #expect((w.flight.gravity(at: .zero) - Vec2(0, -9.81 - 3)).length < 1e-3)
        let b = w.addBody(BodyDef(position: .zero))
        w.addShape(b, .circle(radius: 0.5), ShapeDef(density: 2))
        let weight = w.flight.forces(on: b).gravity
        #expect((weight - w.mass(b) * Vec2(0, -12.81)).length < 1e-2)
        // And the step uses the same pull: after one second it has the speed of a 12.81 m/s² fall.
        for _ in 0..<60 { w.step(dt) }
        #expect(abs(w.linearVelocity(b).y + 12.81) < 0.2)
    }

    // MARK: Drag on bodies

    /// A soccer ball: 0.45 kg, 22 cm across, Cd·A = 0.018 m².
    private func ball(_ w: World, at p: Vec2, velocity: Vec2 = .zero) -> BodyID {
        var def = BodyDef(position: p)
        def.linearVelocity = velocity
        let b = w.addBody(def)
        w.addShape(b, .circle(radius: 0.11), ShapeDef(density: 0.45 / (.pi * 0.11 * 0.11)))
        return b
    }

    @Test func aBodyWithDragFollowsItsPrediction() {
        let w = World()
        w.flight.air = Air(density: 1.225, wind: Vec2(-3, 0))
        let b = ball(w, at: Vec2(0, 2), velocity: Vec2(20, 15))
        w.flight.setDrag(b, area: 0.018)
        var q = PathQuery(position: Vec2(0, 2), velocity: Vec2(20, 15))
        q.mass = w.mass(b); q.dragArea = 0.018; q.dt = dt; q.duration = 2; q.stopsAtShapes = false
        let path = w.predictPath(q)
        var worst: Float = 0
        for i in 1...120 {
            w.step(dt)
            worst = max(worst, (w.center(b) - path.points[i].position).length)
        }
        #expect(worst < 2e-3, "\(worst)")
    }

    /// Weight equals drag at √(2mg / ρ·CdA): 20 m/s for the ball.
    @Test func aBodyFallsAtTerminalSpeed() {
        let w = World()
        w.flight.air = .earth
        let b = ball(w, at: Vec2(0, 1000))
        w.flight.setDrag(b, area: 0.018)
        for _ in 0..<(60 * 15) { w.step(dt) }
        let terminal = (2 * w.mass(b) * g / (1.225 * 0.018)).squareRoot()
        #expect(abs(-w.linearVelocity(b).y - terminal) < 0.02 * terminal, "\(w.linearVelocity(b).y) \(terminal)")
        // There the air holds up the whole weight.
        let f = w.flight.forces(on: b)
        #expect((f.drag + f.gravity).length < 0.03 * f.gravity.length, "\(f)")
        #expect(f.lift == .zero && f.thrust == .zero)
    }

    @Test func dragComesOffAndNeedsAir() {
        let plain = World(), dragged = World()
        let a = ball(plain, at: Vec2(0, 50), velocity: Vec2(8, 0)), b = ball(dragged, at: Vec2(0, 50), velocity: Vec2(8, 0))
        // In a vacuum a drag area changes nothing at all.
        dragged.flight.setDrag(b, area: 0.018)
        #expect(dragged.flight.dragArea(of: b) == 0.018)
        for _ in 0..<60 { plain.step(dt); dragged.step(dt) }
        #expect(plain.center(a) == dragged.center(b))
        // With air it falls behind, and taking the drag off makes the two alike again.
        dragged.flight.air = .earth
        for _ in 0..<30 { plain.step(dt); dragged.step(dt) }
        #expect(dragged.center(b).x < plain.center(a).x - 0.01)
        dragged.flight.setDrag(b, area: nil)
        #expect(dragged.flight.dragArea(of: b) == 0 && !dragged.flight.hasParts)
        let gap = plain.linearVelocity(a) - dragged.linearVelocity(b)
        for _ in 0..<30 { plain.step(dt); dragged.step(dt) }
        #expect((plain.linearVelocity(a) - dragged.linearVelocity(b) - gap).length < 1e-4)
        // A removed body takes its entry with it.
        dragged.flight.setDrag(b, area: 0.018)
        dragged.removeBody(b)
        dragged.step(dt)
        #expect(!dragged.flight.hasParts)
        dragged.flight.setDrag(b, area: 0.018)
        #expect(!dragged.flight.hasParts)
    }

    @Test func windCarriesABodyAlong() {
        let w = World()
        w.gravity = .zero
        w.flight.air = Air(density: 1.225, wind: Vec2(5, 0))
        let b = ball(w, at: .zero)
        w.flight.setDrag(b, area: 0.018)
        var fastest: Float = 0
        for _ in 0..<(60 * 60) {
            w.step(dt)
            fastest = max(fastest, w.linearVelocity(b).x)
        }
        // The gap to the wind's speed closes as u₀ / (1 + k·u₀·t), with k = ½ρ·CdA / m: fast at
        // first, then ever more slowly, and it never overtakes the wind.
        let k = 0.5 * 1.225 * 0.018 / w.mass(b), gap = 5 / (1 + k * 5 * 60)
        #expect(fastest <= 5 && abs(w.linearVelocity(b).x - (5 - gap)) < 0.02, "\(w.linearVelocity(b)) \(5 - gap)")
    }

    /// Air that pushes behind the center of mass turns a body nose first, as feathers turn an arrow.
    @Test func aDartTurnsToPointAlongItsFlight() {
        let w = World()
        w.gravity = .zero
        w.flight.air = .earth
        var def = BodyDef(position: .zero, angle: .pi / 2)
        def.linearVelocity = Vec2(30, 0)
        let b = w.addBody(def)
        w.addShape(b, .capsule(from: Vec2(-0.5, 0), to: Vec2(0.5, 0), radius: 0.02), ShapeDef(density: 5))
        w.flight.setDrag(b, area: 0.02, center: Vec2(-0.45, 0))
        for _ in 0..<(60 * 6) { w.step(dt) }
        let nose = w.transform(b).q.rotate(Vec2(1, 0)), heading = w.linearVelocity(b).normalized
        #expect(nose.dot(heading) > 0.97, "\(nose) \(heading)")
        #expect(abs(w.angularVelocity(b)) < 1)
    }

    /// Light as a feather with a long lever: the case that overshoots if the push forgets that
    /// it also turns the body.
    @Test func offCenterDragOnAFeatherStaysCalm() {
        let w = World()
        w.flight.air = Air(density: 1.225, wind: Vec2(12, 0))
        let b = w.addBody(BodyDef(position: Vec2(0, 20), angle: 1))
        w.addShape(b, .capsule(from: Vec2(-0.1, 0), to: Vec2(0.1, 0), radius: 0.005), ShapeDef(density: 0.5))
        w.flight.setDrag(b, area: 0.05, center: Vec2(-0.1, 0))
        var fastest: Float = 0, spin: Float = 0
        for _ in 0..<240 {
            w.step(dt)
            fastest = max(fastest, w.linearVelocity(b).length); spin = max(spin, abs(w.angularVelocity(b)))
        }
        // The gust whips it round once, which may fling it a little faster than the wind. Then
        // it rides the wind tail first, sinking slowly.
        #expect(fastest < 20 && spin < 200, "\(fastest) \(spin)")
        let v = w.linearVelocity(b)
        #expect(abs(v.x - 12) < 0.5 && v.y < 0 && v.y > -2 && abs(w.angularVelocity(b)) < 3, "\(v) \(w.angularVelocity(b))")
    }

    // MARK: The README

    /// The example in the README's Flight section, so that it cannot go stale without a failure here.
    @Test func theReadmeExampleRuns() {
        let world = World()
        world.flight.air = .earth

        let ball = self.ball(world, at: Vec2(0, 1), velocity: Vec2(20, 20))
        let start = Vec2(0, 1), launch = Vec2(20, 20)
        world.flight.setDrag(ball, area: Flight.ballDragArea(radius: 0.11))
        world.flight.setSpinLift(ball, radius: 0.11)

        var query = PathQuery(position: start, velocity: launch)
        query.mass = world.mass(ball); query.dragArea = world.flight.dragArea(of: ball)
        let path = world.predictPath(query)
        #expect(path.points.count > 10)

        let plane = world.addBody(BodyDef(position: Vec2(0, 500)))
        world.addShape(plane, .box(width: 7, height: 1), ShapeDef(density: 140))
        world.setLinearVelocity(plane, Vec2(45, 0))
        let wing = world.flight.addWing(plane, Flight.Wing(position: Vec2(0.2, 0), angle: 0.03, area: 16))
        let tail = world.flight.addWing(plane, Flight.Wing(position: Vec2(-4, 0), area: 3))
        let prop = world.flight.addPropeller(plane, Flight.Propeller(position: Vec2(2, 0), staticThrust: 3000, topSpeed: 70))
        world.flight.setDeflection(tail, -0.1)
        world.flight.setThrottle(prop, 0.6)
        for _ in 0..<30 { world.step(dt) }
        let now = world.flight.wingState(wing)
        #expect(now.airspeed > 30 && now.liftCoefficient > 0 && !now.isStalled)
        let forces = world.flight.forces(on: plane)
        #expect(forces.lift.y > 0 && forces.thrust.x > 0 && forces.drag.x < 0 && forces.gravity.y < 0)
        // Elevator up pushes the tail down, which lifts the nose.
        #expect(world.angularVelocity(plane) > 0 || world.transform(plane).q.angle > 0)

        let space = World()
        space.gravity = .zero
        let planet = Flight.Planet(radius: 900)
        space.flight.planets = [planet]
        let rocket = space.addBody(BodyDef(position: Vec2(0, 1000)))
        space.addShape(rocket, .box(width: 1, height: 4), ShapeDef(density: 20))
        let engine = space.flight.addThruster(rocket, Flight.Thruster(position: Vec2(0, -2), maxThrust: 6000, exhaustSpeed: 100))
        space.flight.setFuel(rocket, 200)
        space.flight.setThrottle(engine, 1)
        let full = space.mass(rocket)
        for _ in 0..<60 { space.step(dt) }
        #expect(space.mass(rocket) < full - 50 && space.linearVelocity(rocket).y > 10)
        let orbit = Flight.Orbit(around: planet, position: space.center(rocket), velocity: space.linearVelocity(rocket))
        #expect(orbit.apoapsisHeight > orbit.periapsisHeight && orbit.period.isFinite)
    }

    // MARK: A world that does not fly

    /// Air and wind alone attach nothing, so a plain body falls bit for bit as before.
    @Test func airAloneChangesNothing() {
        let plain = worldWithGround(), windy = worldWithGround()
        windy.flight.air = Air(density: 1.225, scaleHeight: 100, wind: Vec2(20, 0))
        var bodies: [BodyID] = []
        for w in [plain, windy] {
            let b = w.addBody(BodyDef(position: Vec2(0, 3), angle: 0.3))
            w.addShape(b, .box(width: 1, height: 0.5), ShapeDef(restitution: 0.4))
            bodies.append(b)
        }
        for _ in 0..<180 { plain.step(dt); windy.step(dt) }
        #expect(plain.transform(bodies[0]) == windy.transform(bodies[1]))
    }

    // MARK: Prediction

    @Test func predictionMatchesAThrow() {
        let w = World()
        var def = BodyDef(position: Vec2(0, 2))
        def.linearVelocity = Vec2(6, 8)
        let b = w.addBody(def)
        w.addShape(b, .circle(radius: 0.1))
        var q = PathQuery(position: Vec2(0, 2), velocity: Vec2(6, 8))
        q.dt = dt; q.duration = 1; q.stopsAtShapes = false
        let path = w.predictPath(q)
        #expect(path.points.count == 61 && path.hit == nil)
        var worst: Float = 0
        for i in 1...60 {
            w.step(dt)
            worst = max(worst, (w.center(b) - path.points[i].position).length)
        }
        #expect(worst < 1e-3, "\(worst)")
    }

    @Test func predictionMatchesAnOrbit() {
        let w = World()
        w.gravity = .zero
        let planet = Flight.Planet(radius: 50, surfaceGravity: g)
        w.flight.planets = [planet]
        let start = Vec2(0, 70), v = Vec2(planet.circularSpeed(atRadius: 70) * 1.1, 0)
        var def = BodyDef(position: start)
        def.linearVelocity = v
        let b = w.addBody(def)
        w.addShape(b, .circle(radius: 0.1))
        var q = PathQuery(position: start, velocity: v)
        q.dt = dt; q.duration = 10; q.stopsAtShapes = false
        let path = w.predictPath(q)
        for _ in 0..<600 { w.step(dt) }
        #expect((w.center(b) - path.points[600].position).length < 0.05)
    }

    /// From 1 m up at (5, 5) m/s: lands after (5 + √(25 + 2g))/g seconds, top at 1 + 25/2g.
    @Test func predictionEndsOnTheGround() {
        let w = worldWithGround()
        let path = w.predictPath(PathQuery(position: Vec2(0, 1), velocity: Vec2(5, 5)))
        let flightTime = (5 + (25 + 2 * g).squareRoot()) / g
        let last = try! #require(path.points.last)
        #expect(path.hit != nil)
        #expect(abs(last.position.y) < 1e-3)
        #expect(abs(last.time - flightTime) < 0.02)
        #expect(abs(last.position.x - 5 * flightTime) < 0.1)
        #expect(abs((path.apex()?.position.y ?? 0) - (1 + 25 / (2 * g))) < 0.03)
        // Times never go backwards, and the start is the first point.
        #expect(path.points.first == PathPoint(time: 0, position: Vec2(0, 1), velocity: Vec2(5, 5)))
        #expect(zip(path.points, path.points.dropFirst()).allSatisfy { $0.time < $1.time })
    }

    @Test func airShortensAPredictedThrow() {
        let w = worldWithGround()
        var q = PathQuery(position: Vec2(0, 1), velocity: Vec2(20, 20))
        q.duration = 10; q.mass = 0.45; q.dragArea = 0.018
        let vacuum = w.predictPath(q)
        w.flight.air = .earth
        let air = w.predictPath(q)
        w.flight.air.wind = Vec2(-10, 0)
        let headwind = w.predictPath(q)
        let reach = [vacuum, air, headwind].map { $0.points.last?.position.x ?? 0 }
        #expect(reach[0] > reach[1] + 5 && reach[1] > reach[2] + 3, "\(reach)")
        // No mass: nothing for the air to slow, rather than a division by zero.
        q.mass = 0
        #expect(w.predictPath(q).points.allSatisfy { $0.position.x.isFinite && $0.position.y.isFinite })
    }

    @Test func predictionToleratesNonsense() {
        let w = World()
        var q = PathQuery(position: Vec2(.nan, 0), velocity: .zero)
        #expect(w.predictPath(q).points.isEmpty)
        q.position = .zero; q.dt = 0
        #expect(w.predictPath(q).points.isEmpty)
        q.dt = 1 / 60; q.duration = 1e9
        #expect(w.predictPath(q).points.count <= 20_001)
    }
}
