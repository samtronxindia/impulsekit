import Foundation
import ImpulseKit

/// Owns the world, builds the scene, and moves it forward in fixed steps.
///
/// A world is used from one thread at a time, so this class lives on the main actor,
/// which is where SwiftUI calls it from.
@MainActor
final class Simulation {
    private(set) var world = World()

    /// Steps per second, 60 or 120. Changing it starts the scene again, because a world
    /// should always be stepped with the same dt.
    var stepsPerSecond = 60 {
        didSet { if stepsPerSecond != oldValue { reset() } }
    }
    var isPaused = false

    /// The fixed body that the floor and walls belong to. The finger's drag joint hangs on it too.
    private var room: BodyID?

    init() { reset() }

    // MARK: The fixed time step

    private var unspent: Float = 0
    private var lastFrame: Date?

    /// Call once per displayed frame. Takes as many whole steps as the time since the last frame holds.
    ///
    /// The engine is never given the frame's own duration: frames come at uneven times, and a
    /// simulation stepped with uneven times is neither stable nor repeatable.
    func advance(to now: Date) {
        defer { lastFrame = now }
        guard let lastFrame, !isPaused else { return }
        let dt = 1 / Float(stepsPerSecond)
        // After a long gap (the app was in the background) do not try to catch up.
        unspent += Float(min(now.timeIntervalSince(lastFrame), 0.1))
        // Rounded, so that a frame which arrives a hair early still gets its step.
        let steps = Int((unspent / dt).rounded())
        for _ in 0..<max(steps, 0) { world.step(dt) }
        unspent -= Float(steps) * dt
    }

    /// One line for the corner of the screen.
    var status: String {
        let stats = world.stats
        let milliseconds = (stats.total * 100).rounded() / 100
        return "\(stats.bodies) bodies  \(stats.particles) particles  \(milliseconds) ms per step"
    }

    // MARK: The scene

    /// The shapes a tap drops, in turn. Between them they use every kind of geometry.
    enum Kind: UInt64, CaseIterable {
        case ball = 1, box, roundedBox, capsule, triangle, hexagon, corner
    }

    private var nextKind = 0

    /// Builds the scene again from nothing.
    func reset() {
        world = World()
        // Stiffness follows the substep rate. 4 substeps at 60 Hz and 2 at 120 Hz are both 240 per second.
        world.substeps = stepsPerSecond >= 120 ? 2 : 4
        unspent = 0
        dragJoint = nil
        isTouching = false
        nextKind = 0

        // The room, 8 m wide: one fixed body with several shapes. +y is up and the floor's top is y = 0.
        let room = world.addBody(BodyDef(type: .fixed))
        self.room = room
        world.addShape(room, .box(width: 9, height: 1, center: Vec2(0, -0.5)))
        world.addShape(room, .segment(from: Vec2(-4, 0), to: Vec2(-4, 30)))           // walls are lines
        world.addShape(room, .segment(from: Vec2(4, 0), to: Vec2(4, 30)))
        world.addShape(room, .box(width: 0.2, height: 1.3, center: Vec2(0.6, 0.65)))  // the pool's edge
        world.addShape(room, .box(width: 2.4, height: 0.15, center: Vec2(0.6, 3.3), angle: -0.6))     // a ramp into the pool
        world.addShape(room, .circle(radius: 0.12, center: Vec2(-0.7, 4.4)))          // the bridge's post

        // A pool of liquid between its edge and the right wall. A liquid needs walls to hold it.
        world.fluid.config.spacing = 0.1
        world.fluid.fill(AABB(lower: Vec2(0.7, 0), upper: Vec2(4, 1)))

        // A cork: lighter than the liquid, so it floats.
        let cork = world.addBody(BodyDef(position: Vec2(1.4, 1.5)))
        world.addShape(cork, .circle(radius: 0.22), ShapeDef(density: 0.3))

        // A bridge of hinged planks, hinged to the room at both ends.
        world.addBridge(from: Vec2(-4, 4.4), to: Vec2(-0.7, 4.4), planks: 9, ground: room)

        // A weight on a soft spring. Joints are made from world points, after the bodies are placed.
        let weight = world.addBody(BodyDef(position: Vec2(2.6, 5.2)))
        world.addShape(weight, .box(width: 0.6, height: 0.6, cornerRadius: 0.1), ShapeDef(density: 2))
        world.addJoint(.spring(world, room, weight, from: Vec2(2.6, 7.6), to: Vec2(2.6, 5.5), hertz: 1.2, dampingRatio: 0.05))

        // A ragdoll: ten bodies and nine hinges with limits, ready-made.
        world.addRagdoll(at: Vec2(3.3, 3.2))

        // One of each kind of shape. The first four land on the bridge, the rest on the ramp.
        for (i, kind) in Kind.allCases.enumerated() {
            add(kind, at: Vec2(-3.3 + 0.75 * Float(i), 5.6 + 0.7 * Float(i)))
        }
    }

    /// Adds one dynamic body. Its `userData` remembers the kind, and the drawing code colors by it.
    func add(_ kind: Kind, at point: Vec2) {
        let body = world.addBody(BodyDef(position: point))
        var material = ShapeDef(density: 1, friction: 0.5, restitution: 0.2)
        material.userData = kind.rawValue
        switch kind {
        case .ball:
            world.addShape(body, .circle(radius: 0.3), material)
        case .box:
            world.addShape(body, .box(width: 0.6, height: 0.5), material)
        case .roundedBox:
            world.addShape(body, .box(width: 0.7, height: 0.5, cornerRadius: 0.12), material)
        case .capsule:
            world.addShape(body, .capsule(from: Vec2(-0.25, 0), to: Vec2(0.25, 0), radius: 0.15), material)
        case .triangle:
            // `polygon` takes any points and returns their convex hull, or nil if they are on one line.
            if let triangle = ConvexShape.polygon([Vec2(-0.35, -0.25), Vec2(0.35, -0.25), Vec2(0, 0.4)]) {
                world.addShape(body, triangle, material)
            }
        case .hexagon:
            world.addShape(body, .regularPolygon(sides: 6, radius: 0.32), material)
        case .corner:
            // Shapes are convex. A body that is not, like this L, gets several shapes.
            world.addShape(body, .box(width: 0.7, height: 0.2), material)
            world.addShape(body, .box(width: 0.2, height: 0.6, center: Vec2(-0.25, 0.4)), material)
        }
    }

    // MARK: The finger

    private var dragJoint: JointID?
    private var isTouching = false
    private var lastTouch = Vec2.zero

    /// A finger went down or moved, at a point in the world.
    func touch(at point: Vec2) {
        if !isTouching {
            isTouching = true
            // A drag joint pulls a body toward a target, as hard as `maxForce` allows.
            if let room, let body = world.body(at: point, radius: 0.25) {
                dragJoint = world.addJoint(.drag(world, ground: room, body, at: point, maxForce: 500 * world.mass(body)))
            }
        } else if let dragJoint {
            world.setTarget(dragJoint, point)
        }
        lastTouch = point
    }

    /// The finger lifted. If it was not holding a body, the next kind of shape drops where it was.
    func endTouch() {
        if let dragJoint {
            world.removeJoint(dragJoint)
        } else if isTouching, abs(lastTouch.x) < 3.6, lastTouch.y > 0.4, world.stats.bodies < 300 {
            add(Kind.allCases[nextKind % Kind.allCases.count], at: lastTouch)
            nextKind += 1
        }
        dragJoint = nil
        isTouching = false
    }
}
