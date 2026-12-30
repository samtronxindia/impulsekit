/// A recording of one step, phase by phase, for showing how the solver works.
/// Pass one to `world.step(_:trace:)`; recording costs time, so only do it when stepping by hand.
public final class StepTrace {
    public enum Phase: Sendable, Equatable {
        case start, broadPhase, narrowPhase
        case integrateVelocities(substep: Int), warmStart(substep: Int), solve(substep: Int)
        case integratePositions(substep: Int), relax(substep: Int)
        case restitution, finalize, fluid

        /// Counted from 0; nil for phases that run once per step.
        public var substep: Int? {
            switch self {
            case .integrateVelocities(let i), .warmStart(let i), .solve(let i), .integratePositions(let i), .relax(let i): return i
            default: return nil
            }
        }
        public var title: String {
            switch self {
            case .start: return "Start of step"
            case .broadPhase: return "Broad phase"
            case .narrowPhase: return "Narrow phase"
            case .integrateVelocities(let i): return "Substep \(i + 1): apply forces"
            case .warmStart(let i): return "Substep \(i + 1): warm start"
            case .solve(let i): return "Substep \(i + 1): solve"
            case .integratePositions(let i): return "Substep \(i + 1): move"
            case .relax(let i): return "Substep \(i + 1): relax"
            case .restitution: return "Bounce"
            case .finalize: return "Finish"
            case .fluid: return "Fluid"
            }
        }
        /// One or two plain sentences for a student.
        public var explanation: String {
            switch self {
            case .start:
                return "Everything is where the last step left it."
            case .broadPhase:
                return "A tree of bounding boxes finds the pairs of shapes that are close enough to touch. Most pairs are ruled out here without looking at the shapes themselves."
            case .narrowPhase:
                return "For each close pair, find the exact contact points, the direction to push them apart (the normal), and how far apart or overlapped they are."
            case .integrateVelocities:
                return "Gravity and other forces change the velocities: v += a·h, where h is the length of a substep. For now, bodies ignore each other."
            case .warmStart:
                return "Apply the contact and joint impulses from last time as a first guess. In a resting pile they are already almost right."
            case .solve:
                return "Visit each joint and contact in turn and apply the impulse that stops the bodies from moving into each other, limited by friction sideways. Overlaps get a gentle extra push outward."
            case .integratePositions:
                return "Move every body with its corrected velocity: x += v·h."
            case .relax:
                return "Solve again without the extra push, so that fixing an overlap does not leave bodies flying apart."
            case .restitution:
                return "Contacts that hit fast enough bounce: they leave at the approach speed times the restitution."
            case .finalize:
                return "Update the bounding boxes, stop fast bodies at anything they would have jumped through, and let groups that have been still for half a second fall asleep."
            case .fluid:
                return "The liquid's particles move and exchange pushes with the bodies."
            }
        }
    }
    public struct BodyState: Sendable { public var id: BodyID; public var transform: Transform; public var center: Vec2; public var linearVelocity: Vec2; public var angularVelocity: Float }
    public struct Frame: Sendable {
        /// The phase that has just finished.
        public var phase: Phase
        public var bodies: [BodyState]
        /// Impulses are those accumulated so far.
        public var contacts: [ContactInfo]
    }
    public internal(set) var frames: [Frame] = []
    public init() {}

    func record(_ phase: Phase, _ world: World) {
        var frame = Frame(phase: phase, bodies: [], contacts: [])
        for i in 0..<world.bodies.count where world.bodies[i].isAlive {
            let b = world.bodies[i]
            frame.bodies.append(BodyState(id: world.bodyID(Int32(i)), transform: b.transform, center: b.center, linearVelocity: b.linearVelocity, angularVelocity: b.angularVelocity))
        }
        for i in 0..<world.contacts.all.count {
            let c = world.contacts.all[i]
            if c.shapeA != K.nullIndex && c.manifold.count > 0 && !c.isSensor { frame.contacts.append(world.info(c)) }
        }
        frames.append(frame)
    }
}
