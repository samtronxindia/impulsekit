import Testing
import ImpulseKit

// A plank bridge across a gap with a weight on it: a ready-made assembly, its joints,
// and reading the force that a joint carries.

/// Two cliffs 8 m apart, a bridge of 16 planks between them and a 2 kg box in the middle.
func makeBridge() -> (world: World, bridge: Bridge, load: BodyID) {
    let world = World()

    // One fixed body can carry several shapes. These are the two cliffs, with their tops at y = 0.
    let ground = world.addBody(BodyDef(type: .fixed))
    world.addShape(ground, .box(width: 10, height: 4, center: Vec2(-9, -2)))
    world.addShape(ground, .box(width: 10, height: 4, center: Vec2(9, -2)))

    // `addBridge` makes the planks, hinges them end to end, and hinges both ends to `ground`.
    let bridge = world.addBridge(from: Vec2(-4, 0), to: Vec2(4, 0), planks: 16, ground: ground)

    let load = world.addBody(BodyDef(position: Vec2(0, 0.6)))
    world.addShape(load, .box(width: 1, height: 1), ShapeDef(density: 2))
    return (world, bridge, load)
}

@Test func bridgeCarriesItsLoad() throws {
    let (world, bridge, load) = makeBridge()
    for _ in 0..<600 { world.step(1 / 60) }                // 10 seconds

    // The box is still on the bridge, which sags about 0.6 m under it.
    let p = world.transform(load).p
    #expect(abs(p.x) < 0.5)
    #expect(p.y > -1.5 && p.y < 0.6)

    // No joint has gone: a joint that broke or was removed is no longer valid.
    #expect(bridge.joints.allSatisfy { world.isValid($0) })

    // `info` gives the force in a joint over the last step, in newtons. Each end holds up half
    // of the weight, and pulls much harder than that because the planks hang at a shallow angle.
    var weight = world.mass(load) * 9.81
    for plank in bridge.planks { weight += world.mass(plank) * 9.81 }
    let left = try #require(world.info(bridge.joints[0]))
    let right = try #require(world.info(bridge.joints[bridge.joints.count - 1]))
    #expect(left.force > 0.5 * weight)
    #expect(right.force > 0.5 * weight)
}
