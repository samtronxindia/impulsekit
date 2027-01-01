import Testing
import ImpulseKit

// Saving a game in the middle of the action, and a rewind button.

/// What a game writes to its save file: the world, and the ids it needs to find its things again.
/// In an app, make this `Codable` with `var world: Data`, and encode it as you like.
struct SavedGame {
    var world: [UInt8]
    var ball: BodyID
    var score: Int
}

/// A ball thrown at a wall of boxes.
func makeKnockdown() -> (world: World, ball: BodyID) {
    let world = World()
    let ground = world.addBody(BodyDef(type: .fixed))
    world.addShape(ground, .box(width: 40, height: 1, center: Vec2(0, -0.5)))
    for row in 0..<5 {
        for column in 0..<3 {
            let box = world.addBody(BodyDef(position: Vec2(5 + Float(column), 0.5 + Float(row))))
            world.addShape(box, .box(width: 1, height: 1))
        }
    }
    var def = BodyDef(position: Vec2(-2, 2))
    def.linearVelocity = Vec2(18, 3)
    let ball = world.addBody(def)
    world.addShape(ball, .circle(radius: 0.4), ShapeDef(density: 5))
    return (world, ball)
}

@Test func savedGameGoesOnWhereItStopped() throws {
    let (world, ball) = makeKnockdown()
    for _ in 0..<30 { world.step(1 / 60) }                 // the ball is among the boxes
    let file = SavedGame(world: world.snapshot().bytes, ball: ball, score: 3)

    // Later, after a new start of the app. Nil means damaged, or written by another format of the
    // engine: start the level afresh then.
    let snapshot = try #require(WorldSnapshot(bytes: file.world))
    let loaded = World()
    loaded.restore(snapshot)

    // Both fall down in exactly the same way.
    for _ in 0..<120 { world.step(1 / 60); loaded.step(1 / 60) }
    #expect(loaded.transform(file.ball).p == world.transform(ball).p)
    #expect(loaded.snapshot() == world.snapshot())
}

@Test func rewindGoesBackInTime() {
    let (world, ball) = makeKnockdown()
    var history: [WorldSnapshot] = []
    var places: [Vec2] = []
    for step in 0..<90 {
        if step % 6 == 0 {                                 // ten times a second
            history.append(world.snapshot())
            places.append(world.transform(ball).p)
        }
        world.step(1 / 60)
    }
    while let moment = history.popLast() {                 // the button is held down
        world.restore(moment)
        #expect(world.transform(ball).p == places.removeLast())
    }
}
