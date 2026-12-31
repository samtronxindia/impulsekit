import ImpulseKit

/// A scene to time. Each one builds exactly the same world on every run and every device.
///
/// Sleeping is switched off in all of them, so nothing gets cheaper by coming to rest:
/// every body and every contact is solved in every step.
public enum BenchmarkScene: String, CaseIterable, Sendable, Identifiable {
    /// 300 boxes stacked 24 rows high. Nothing moves, so this is the cost of holding a pile up.
    case pyramid
    /// 300 mixed shapes in a turning drum. Everything keeps moving and contacts come and go.
    case tumbler
    /// The same with 1,000 shapes in a larger drum.
    case bigTumbler
    /// A paddle wheel stirs about 2,000 liquid particles and 100 boxes and balls.
    case liquid
    /// 30 ragdolls: 300 bodies held together by 270 hinges with limits.
    case ragdolls

    public var id: String { rawValue }

    public var title: String {
        switch self {
        case .pyramid: return "Pyramid"
        case .tumbler: return "Tumbler"
        case .bigTumbler: return "Big tumbler"
        case .liquid: return "Liquid and bodies"
        case .ragdolls: return "Ragdolls"
        }
    }

    /// One line on what is in the scene.
    public var detail: String {
        switch self {
        case .pyramid: return "300 boxes stacked 24 rows high, at rest"
        case .tumbler: return "300 boxes, balls, capsules and hexagons in a turning drum"
        case .bigTumbler: return "1,000 boxes, balls, capsules and hexagons in a turning drum"
        case .liquid: return "a paddle wheel stirs about 2,000 liquid particles and 100 boxes and balls"
        case .ragdolls: return "30 ragdolls dropped on pegs: 300 bodies and 270 hinges"
        }
    }

    /// A new world with the scene in it, ready to step.
    public func makeWorld() -> World {
        switch self {
        case .pyramid: return Self.makePyramid(rows: 24)
        case .tumbler: return Self.makeTumbler(count: 300)
        case .bigTumbler: return Self.makeTumbler(count: 1000)
        case .liquid: return Self.makeLiquid()
        case .ragdolls: return Self.makeRagdolls(count: 30)
        }
    }

    /// A pyramid of half-meter boxes. 24 rows are 24 + 23 + ... + 1 = 300 boxes.
    static func makePyramid(rows: Int) -> World {
        let world = World()
        world.allowSleep = false

        let ground = world.addBody(BodyDef(type: .fixed))
        world.addShape(ground, .box(width: 40, height: 1, center: Vec2(0, -0.5)))     // top at y = 0

        let size: Float = 0.5
        for row in 0..<rows {
            let count = rows - row
            let left = -0.5 * size * Float(count - 1)
            for i in 0..<count {
                let box = world.addBody(BodyDef(position: Vec2(left + size * Float(i), size * (Float(row) + 0.5))))
                world.addShape(box, .box(width: size, height: size))
            }
        }
        return world
    }

    /// A square drum that turns at half a radian per second, about a quarter full of small shapes.
    static func makeTumbler(count: Int) -> World {
        let world = World()
        world.allowSleep = false

        // The drum is one kinematic body: it moves at the velocity it is given and is never pushed.
        let side = (0.4 * Float(count)).squareRoot()          // 300 shapes: 11 m. 1,000 shapes: 20 m
        let half = 0.5 * side, wall: Float = 1
        var drumDef = BodyDef(type: .kinematic)
        drumDef.angularVelocity = 0.5
        let drum = world.addBody(drumDef)
        world.addShape(drum, .box(width: side + 2 * wall, height: wall, center: Vec2(0, -half - 0.5 * wall)))
        world.addShape(drum, .box(width: side + 2 * wall, height: wall, center: Vec2(0, half + 0.5 * wall)))
        world.addShape(drum, .box(width: wall, height: side, center: Vec2(-half - 0.5 * wall, 0)))
        world.addShape(drum, .box(width: wall, height: side, center: Vec2(half + 0.5 * wall, 0)))

        // The shapes start in rows on the drum's floor.
        let pitch: Float = 0.45
        let columns = Int((side - 0.5) / pitch)
        for i in 0..<count {
            let column = i % columns, row = i / columns
            let x = (Float(column) - 0.5 * Float(columns - 1)) * pitch
            let body = world.addBody(BodyDef(position: Vec2(x, -half + 0.3 + pitch * Float(row))))
            world.addShape(body, smallShape(i), ShapeDef(density: 1, friction: 0.4))
        }
        return world
    }

    /// A tank of liquid with a paddle wheel in the middle, and bodies dropped in on both sides.
    static func makeLiquid() -> World {
        let world = World()
        world.allowSleep = false

        let tank = world.addBody(BodyDef(type: .fixed))
        world.addShape(tank, .box(width: 12, height: 1, center: Vec2(5, -0.5)))       // floor, top at y = 0
        world.addShape(tank, .box(width: 1, height: 14, center: Vec2(-0.5, 6.5)))     // left wall, face at x = 0
        world.addShape(tank, .box(width: 1, height: 14, center: Vec2(10.5, 6.5)))     // right wall, face at x = 10

        // 10 m by 2 m of liquid at 0.1 m between particles: about 2,000 of them.
        world.fluid.config.spacing = 0.1
        world.fluid.fill(AABB(lower: Vec2(0, 0), upper: Vec2(10, 2)))

        // The paddle wheel is kinematic: it turns at a steady rate whatever pushes on it,
        // so the liquid and the bodies never come to rest.
        var wheelDef = BodyDef(type: .kinematic, position: Vec2(5, 1.7))
        wheelDef.angularVelocity = 1.5
        let wheel = world.addBody(wheelDef)
        world.addShape(wheel, .box(width: 3, height: 0.25))
        world.addShape(wheel, .box(width: 0.25, height: 3))

        // 50 bodies above each side of the wheel. Half are lighter than the liquid and float, half sink.
        for i in 0..<100 {
            let column = i % 10, row = i / 10
            let x = column < 5 ? 0.6 + 0.6 * Float(column) : 7.0 + 0.6 * Float(column - 5)
            let body = world.addBody(BodyDef(position: Vec2(x, 2.6 + 0.5 * Float(row))))
            let floats = (column + row) % 2 == 0
            let geometry: ConvexShape = i % 3 == 0 ? .circle(radius: 0.18) : .box(width: 0.36, height: 0.36)
            world.addShape(body, geometry, ShapeDef(density: floats ? 0.4 : 2, friction: 0.4))
        }
        return world
    }

    /// Ragdolls dropped in rows onto the ground and a few round pegs, between two walls.
    static func makeRagdolls(count: Int) -> World {
        let world = World()
        world.allowSleep = false

        let ground = world.addBody(BodyDef(type: .fixed))
        world.addShape(ground, .box(width: 40, height: 1, center: Vec2(0, -0.5)))
        world.addShape(ground, .box(width: 1, height: 14, center: Vec2(-10, 7)))
        world.addShape(ground, .box(width: 1, height: 14, center: Vec2(10, 7)))
        for i in 0..<5 {
            world.addShape(ground, .circle(radius: 0.4, center: Vec2(-6 + 3 * Float(i), 1.2)))
        }

        // Each ragdoll is 10 bodies and 9 hinges, 1.8 m tall, with its hips at the point given.
        for i in 0..<count {
            let column = i % 10, row = i / 10
            world.addRagdoll(at: Vec2(-7.6 + 1.6 * Float(column) + 0.3 * Float(row), 3.5 + 2.4 * Float(row)))
        }
        return world
    }

    /// Four kinds of shape, all about 0.35 m across, in turn.
    private static func smallShape(_ i: Int) -> ConvexShape {
        switch i % 4 {
        case 0: return .box(width: 0.36, height: 0.36)
        case 1: return .circle(radius: 0.18)
        case 2: return .capsule(from: Vec2(-0.12, 0), to: Vec2(0.12, 0), radius: 0.1)
        default: return .regularPolygon(sides: 6, radius: 0.2)
        }
    }
}
