import SwiftUI
import ImpulseKit

/// Maps meters to points. The world has +y up and the screen has +y down, so y is flipped.
struct Camera {
    /// Points per meter.
    var scale: CGFloat
    /// Where the world's (0, 0) is on the screen.
    var origin: CGPoint

    /// Shows the room, 8 m wide, with its floor near the bottom edge.
    init(viewSize: CGSize) {
        scale = max(1, min(viewSize.width / 8.4, viewSize.height / 9))
        origin = CGPoint(x: viewSize.width / 2, y: viewSize.height - 0.4 * scale)
    }

    func screen(_ p: Vec2) -> CGPoint {
        CGPoint(x: origin.x + CGFloat(p.x) * scale, y: origin.y - CGFloat(p.y) * scale)
    }

    func world(_ p: CGPoint) -> Vec2 {
        Vec2(Float((p.x - origin.x) / scale), Float((origin.y - p.y) / scale))
    }
}

/// Draws a world into a SwiftUI `Canvas`: the liquid, every shape, and the joints.
///
/// The engine knows nothing about drawing. It hands out what is where, and this is one way to show it.
enum WorldRenderer {
    /// Indexed by a shape's `userData`. 0 is everything that did not set one.
    static let palette: [Color] = [.blue, .orange, .green, .pink, .purple, .teal, .red, .indigo]
    static let fixedColor = Color(white: 0.5)
    static let asleepColor = Color(white: 0.72)

    static func draw(_ world: World, in context: inout GraphicsContext, camera: Camera) {
        drawLiquid(world, &context, camera)
        world.forEachShape { shape in draw(shape, &context, camera) }
        world.forEachJoint { _, joint in draw(joint, &context, camera) }
    }

    /// Each particle is a dot. Read `positions` right after a step and do not keep it.
    private static func drawLiquid(_ world: World, _ context: inout GraphicsContext, _ camera: Camera) {
        guard world.fluid.count > 0 else { return }
        let radius = 0.6 * CGFloat(world.fluid.config.spacing) * camera.scale
        var drops = Path()
        for p in world.fluid.positions {
            let c = camera.screen(p)
            drops.addEllipse(in: CGRect(x: c.x - radius, y: c.y - radius, width: 2 * radius, height: 2 * radius))
        }
        context.fill(drops, with: .color(.cyan))
    }

    /// Every shape is 1 to 8 points and a radius, so there are only three cases to draw.
    private static func draw(_ shape: ShapeInfo, _ context: inout GraphicsContext, _ camera: Camera) {
        let geometry = shape.geometry
        // The points are in the body's own frame. Its transform takes them to the world.
        let points = (0..<Int(geometry.count)).map { camera.screen(shape.transform.apply(geometry.point($0))) }
        let radius = CGFloat(geometry.radius) * camera.scale

        let color: Color
        if shape.bodyType != .dynamic {
            color = fixedColor
        } else if !shape.isAwake {
            color = asleepColor                             // bodies at rest fall asleep and cost nothing
        } else {
            color = palette[Int(shape.userData % UInt64(palette.count))]
        }

        switch points.count {
        case 1:
            // A circle: one point and a radius. The spoke shows how far it has turned.
            let center = points[0]
            let circle = Path(ellipseIn: CGRect(x: center.x - radius, y: center.y - radius, width: 2 * radius, height: 2 * radius))
            context.fill(circle, with: .color(color))
            var spoke = Path()
            spoke.move(to: center)
            spoke.addLine(to: camera.screen(shape.transform.apply(geometry.point(0) + Vec2(geometry.radius, 0))))
            context.stroke(spoke, with: .color(.white.opacity(0.8)), lineWidth: 1.5)
        case 2:
            // A capsule: a line with a radius. A segment is the same with radius 0.
            var line = Path()
            line.move(to: points[0])
            line.addLine(to: points[1])
            context.stroke(line, with: .color(color), style: StrokeStyle(lineWidth: max(2 * radius, 2), lineCap: .round))
        default:
            // A polygon. Its real edge is `radius` outside the points, so a rounded box is the
            // polygon filled, plus a thick round line along its outline.
            var outline = Path()
            outline.addLines(points)
            outline.closeSubpath()
            context.fill(outline, with: .color(color))
            if radius > 0 {
                context.stroke(outline, with: .color(color), style: StrokeStyle(lineWidth: 2 * radius, lineJoin: .round))
            }
        }
    }

    /// Springs, rods and the finger's drag joint are lines. Every other joint is a pin at its anchor.
    private static func draw(_ joint: JointInfo, _ context: inout GraphicsContext, _ camera: Camera) {
        let a = camera.screen(joint.anchorA), b = camera.screen(joint.anchorB)
        switch joint.kind {
        case .distance, .mouse:
            var line = Path()
            line.move(to: a)
            line.addLine(to: b)
            let style = joint.isSpring ? StrokeStyle(lineWidth: 2, dash: [5, 4]) : StrokeStyle(lineWidth: 2)
            context.stroke(line, with: .color(.primary), style: style)
        default:
            let pin = Path(ellipseIn: CGRect(x: b.x - 2.5, y: b.y - 2.5, width: 5, height: 5))
            context.fill(pin, with: .color(.primary))
        }
    }
}
