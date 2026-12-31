import Testing
import ImpulseKit

// A stack of boxes on the ground: the smallest scene that shows bodies, shapes and stepping.
//
// To use it in an app, copy `makeStackOfBoxes`, keep the world, and call `world.step(1 / 60)`
// once per frame. Read where each box is with `world.transform(box)`.

/// Ten half-meter boxes stacked on fixed ground. Returns the boxes from bottom to top.
func makeStackOfBoxes() -> (world: World, boxes: [BodyID]) {
    let world = World()                                    // gravity is (0, -9.81): +y is up

    // The ground is one fixed body. Its box is 20 m wide, with its top at y = 0.
    let ground = world.addBody(BodyDef(type: .fixed))
    world.addShape(ground, .box(width: 20, height: 1, center: Vec2(0, -0.5)))

    // A body is a placement. A shape gives it size, mass and friction.
    var boxes: [BodyID] = []
    for i in 0..<10 {
        let box = world.addBody(BodyDef(position: Vec2(0, 0.25 + 0.5 * Float(i))))
        world.addShape(box, .box(width: 0.5, height: 0.5), ShapeDef(density: 1, friction: 0.6))
        boxes.append(box)
    }
    return (world, boxes)
}

@Test func stackOfBoxesStaysUpAndFallsAsleep() {
    let (world, boxes) = makeStackOfBoxes()
    for _ in 0..<300 { world.step(1 / 60) }                // 5 seconds, always the same dt

    // The top box is still on top: 4.75 m up, less a few centimeters of settling.
    let top = world.transform(boxes[9]).p
    #expect(abs(top.x) < 0.1)
    #expect(abs(top.y - 4.75) < 0.1)

    // Nothing moves any more, so the engine has put the whole stack to sleep.
    #expect(boxes.allSatisfy { !world.isAwake($0) })
    #expect(world.kineticEnergy() == 0)
}
