import Testing
import ImpulseKit

// A car on flat ground: a ready-made assembly with motors, driven and then braked.

/// A car just above 400 m of flat ground, facing +x.
func makeCar() -> (world: World, car: Car) {
    let world = World()
    let ground = world.addBody(BodyDef(type: .fixed))
    world.addShape(ground, .box(width: 400, height: 1, center: Vec2(0, -0.5)))

    // The chassis is at the point given. The wheels hang 0.4 m lower, on springs.
    let car = world.addCar(at: Vec2(0, 0.8))
    return (world, car)
}

@Test func carDrivesAndBrakes() {
    let (world, car) = makeCar()
    let dt: Float = 1 / 60
    for _ in 0..<60 { world.step(dt) }                     // let it settle on its springs

    // Throttle runs from -1 to 1, and 1 is full ahead toward +x. Calling `drive` every frame
    // is fine: it does nothing when the throttle has not changed.
    car.drive(world, throttle: 1)
    for _ in 0..<300 { world.step(dt) }                    // 5 seconds
    #expect(world.transform(car.chassis).p.x > 20)

    // Top speed is the wheels' top turning speed times their radius, 0.32 m.
    let speed = world.linearVelocity(car.chassis).x
    #expect(abs(speed - car.topWheelSpeed * 0.32) < 1.5)

    // It stayed on its wheels.
    #expect(abs(world.transform(car.chassis).q.angle) < 0.3)

    car.brake(world)
    for _ in 0..<300 { world.step(dt) }
    #expect(abs(world.linearVelocity(car.chassis).x) < 0.1)
}
