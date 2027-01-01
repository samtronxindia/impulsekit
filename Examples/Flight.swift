import Testing
import ImpulseKit

// Flight: a ball that feels the air, a path worked out before the throw, and a rocket that
// burns its fuel. Everything is on `world.flight`, and off until used.

/// A football-sized ball in the air of Earth, 1 m above the ground and thrown up and to the right.
func makeThrow() -> (world: World, ball: BodyID, path: PredictedPath) {
    let world = World()
    world.flight.air = .earth

    let ground = world.addBody(BodyDef(type: .fixed))
    world.addShape(ground, .box(width: 200, height: 1, center: Vec2(0, -0.5)))

    let start = Vec2(0, 1), velocity = Vec2(15, 15)
    var def = BodyDef(position: start)
    def.linearVelocity = velocity
    let ball = world.addBody(def)
    world.addShape(ball, .circle(radius: 0.11), ShapeDef(density: 11))      // about 0.42 kg
    world.flight.setDrag(ball, area: Flight.ballDragArea(radius: 0.11))

    // Where it will go, for an aiming line. This does not touch the world.
    var query = PathQuery(position: start, velocity: velocity)
    query.mass = world.mass(ball)
    query.dragArea = world.flight.dragArea(of: ball)
    return (world, ball, world.predictPath(query))
}

@Test func ballFollowsItsPredictedPath() {
    let (world, ball, path) = makeThrow()
    for i in 1...60 {                                       // one point per step, and the start
        world.step(1 / 60)
        #expect((world.transform(ball).p - path.points[i].position).length < 0.01)
    }
    #expect(path.hit != nil)                                // it ends on the ground
}

/// A rocket in empty space with its engine at the tail.
func makeRocket() -> (world: World, rocket: BodyID, engine: Flight.ThrusterID) {
    let world = World()
    world.gravity = .zero
    let rocket = world.addBody()
    world.addShape(rocket, .box(width: 1, height: 4), ShapeDef(density: 25))   // 100 kg empty
    world.flight.setFuel(rocket, 100)                                          // kilograms, and part of the mass
    let engine = world.flight.addThruster(rocket, Flight.Thruster(position: Vec2(0, -2), maxThrust: 5000, exhaustSpeed: 100))
    return (world, rocket, engine)
}

@Test func rocketReachesTheSpeedOfTheRocketEquation() {
    let (world, rocket, engine) = makeRocket()
    world.flight.setThrottle(engine, 1)
    for _ in 0..<180 { world.step(1 / 60) }                 // 50 kg per second: empty after 2 seconds
    #expect(world.flight.fuel(rocket) == 0)
    let expected = Flight.deltaV(exhaustSpeed: 100, fullMass: 200, emptyMass: 100)   // 69 m/s
    #expect(abs(world.linearVelocity(rocket).y / expected - 1) < 0.01)
}
