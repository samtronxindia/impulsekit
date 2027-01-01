// Ready-made groups of bodies and joints. Parts of one assembly never collide with each other:
// overlapping neighbors would fight their joints.

/// A chain of capsules.
public struct Rope: Codable, Sendable {
    /// From the `from` end to the `to` end.
    public var bodies: [BodyID] = []
    /// One hinge between each two links, plus one for each anchored end.
    public var joints: [JointID] = []
}

/// Planks hinged end to end between two points on the ground.
public struct Bridge: Codable, Sendable {
    public var planks: [BodyID] = []
    public var joints: [JointID] = []
}

public struct Ragdoll: Codable, Sendable {
    public var head: BodyID
    public var torso: BodyID
    /// Upper then lower; left then right.
    public var arms: [BodyID] = []
    public var legs: [BodyID] = []
    public var joints: [JointID] = []
    public var bodies: [BodyID] { [head, torso] + arms + legs }
}

public struct Car: Codable, Sendable {
    public var chassis: BodyID
    /// Rear, then front.
    public var wheels: [BodyID] = []
    /// Suspension and motor of each wheel, in the same order.
    public var motorJoints: [JointID] = []
    /// Radians per second at full throttle.
    public var topWheelSpeed: Float = 40
    /// N·m per wheel.
    public var torque: Float = 0

    /// `throttle` runs from -1 (full reverse) to 1 (full ahead, toward +x). Zero lets the car roll.
    public func drive(_ world: World, throttle: Float) {
        let t = max(-1, min(1, throttle))
        for j in motorJoints { world.setMotor(j, enabled: t != 0, speed: -t * topWheelSpeed, maxForce: abs(t) * torque) }
    }
    public func brake(_ world: World) {
        for j in motorJoints { world.setMotor(j, enabled: true, speed: 0, maxForce: 2 * torque) }
    }
}

extension World {
    /// A straight rope. Each end is hinged to its anchor body, if given; else it hangs free.
    @discardableResult
    public func addRope(from a: Vec2, to b: Vec2, segments: Int, thickness: Float = 0.1, anchorA: BodyID? = nil, anchorB: BodyID? = nil) -> Rope {
        var rope = Rope()
        let chain = addChain(from: a, to: b, links: segments, thickness: thickness, density: 3, rounded: true, anchorA: anchorA, anchorB: anchorB)
        rope.bodies = chain.bodies; rope.joints = chain.joints
        if let anchorA, let anchorB {
            // Many hinges in a row stretch under a heavy load, since each solve passes the load
            // on by one link. One string from end to end carries it directly.
            var s = JointDef.string(self, anchorA, anchorB, from: a, to: b)
            s.collideConnected = true
            rope.joints.append(addJoint(s))
        }
        return rope
    }

    @discardableResult
    public func addBridge(from a: Vec2, to b: Vec2, planks: Int, ground: BodyID, thickness: Float = 0.15) -> Bridge {
        let chain = addChain(from: a, to: b, links: planks, thickness: thickness, density: 5, rounded: false, anchorA: ground, anchorB: ground)
        return Bridge(planks: chain.bodies, joints: chain.joints)
    }

    /// Links hinged end to end from `a` to `b`, with the hinges on the line.
    private func addChain(from a: Vec2, to b: Vec2, links: Int, thickness: Float, density: Float, rounded: Bool, anchorA: BodyID?, anchorB: BodyID?) -> (bodies: [BodyID], joints: [JointID]) {
        let n = max(links, 1), link = (b - a) / Float(n), length = link.length
        let angle = length > 0 ? fastAngle(Rot(c: link.x / length, s: link.y / length)) : 0
        let r = 0.5 * thickness
        let shape = rounded
            ? ConvexShape.capsule(from: Vec2(-0.5 * length, 0), to: Vec2(0.5 * length, 0), radius: r)
            : ConvexShape.box(width: length, height: thickness)
        var bodies: [BodyID] = [], joints: [JointID] = []
        var def = ShapeDef(density: density)
        var previous = anchorA
        for i in 0..<n {
            var bd = BodyDef(position: a + (Float(i) + 0.5) * link, angle: angle)
            bd.angularDamping = 0.2
            let body = addBody(bd)
            if i == 0 { def.filter.group = assemblyGroup(body) }
            addShape(body, shape, def)
            if let previous { joints.append(addJoint(.hinge(self, previous, body, at: a + Float(i) * link))) }
            bodies.append(body)
            previous = body
        }
        if let previous, let anchorB { joints.append(addJoint(.hinge(self, previous, anchorB, at: b))) }
        return (bodies, joints)
    }

    /// A jointed figure 1.8 m tall at `scale` 1, with its hips at `p`.
    @discardableResult
    public func addRagdoll(at p: Vec2, scale s: Float = 1) -> Ragdoll {
        var def = ShapeDef(density: 2, friction: 0.5)
        func part(_ a: Vec2, _ b: Vec2, _ radius: Float) -> BodyID {
            let mid = 0.5 * (a + b)
            var bd = BodyDef(position: p + s * mid)
            bd.angularDamping = 0.3
            let body = addBody(bd)
            if def.filter.group == 0 { def.filter.group = assemblyGroup(body) }
            addShape(body, a == b ? .circle(radius: s * radius) : .capsule(from: s * (a - mid), to: s * (b - mid), radius: s * radius), def)
            return body
        }
        let torso = part(Vec2(0, 0.05), Vec2(0, 0.45), 0.14)
        let head = part(Vec2(0, 0.77), Vec2(0, 0.77), 0.13)
        var doll = Ragdoll(head: head, torso: torso)

        let friction = 0.02 * mass(torso) * 9.81 * s
        /// A hinge with stops and a little friction, like a tired muscle.
        func pin(_ a: BodyID, _ b: BodyID, _ at: Vec2, _ lower: Float, _ upper: Float) {
            var j = JointDef.hinge(self, a, b, at: p + s * at)
            j.enableLimit = true; j.lowerLimit = lower; j.upperLimit = upper
            j.enableMotor = true; j.motorSpeed = 0; j.maxMotorForce = friction
            doll.joints.append(addJoint(j))
        }
        pin(torso, head, Vec2(0, 0.62), -0.6, 0.6)
        for side: Float in [-1, 1] {
            let shoulder = Vec2(side * 0.12, 0.45), elbow = Vec2(side * 0.17, 0.16), hand = Vec2(side * 0.19, -0.12)
            let upperArm = part(shoulder, elbow, 0.05), lowerArm = part(elbow, hand, 0.04)
            doll.arms += [upperArm, lowerArm]
            pin(torso, upperArm, shoulder, side > 0 ? -0.8 : -2.6, side > 0 ? 2.6 : 0.8)
            pin(upperArm, lowerArm, elbow, side > 0 ? -0.1 : -2.3, side > 0 ? 2.3 : 0.1)

            let hip = Vec2(side * 0.07, 0), knee = Vec2(side * 0.09, -0.44), foot = Vec2(side * 0.1, -0.84)
            let thigh = part(hip, knee, 0.07), shin = part(knee, foot, 0.055)
            doll.legs += [thigh, shin]
            pin(torso, thigh, hip, side > 0 ? -0.4 : -1.6, side > 0 ? 1.6 : 0.4)
            pin(thigh, shin, knee, side > 0 ? -2.2 : -0.05, side > 0 ? 0.05 : 2.2)
        }
        return doll
    }

    /// A two-wheeled car about 2.5 m long with its chassis at `p`, wheels 0.4 m lower. Drives toward +x.
    @discardableResult
    public func addCar(at p: Vec2, scale s: Float = 1) -> Car {
        let chassis = addBody(BodyDef(position: p))
        var def = ShapeDef(density: 4, friction: 0.3)
        def.filter.group = assemblyGroup(chassis)
        let hull = [Vec2(-1.25, -0.3), Vec2(1.25, -0.3), Vec2(1.25, 0), Vec2(0.35, 0.45), Vec2(-0.75, 0.45), Vec2(-1.25, 0.1)].map { s * $0 }
        addShape(chassis, .fromCCW(hull, radius: 0), def)
        var car = Car(chassis: chassis)
        def.density = 3; def.friction = 1.5
        for x: Float in [-0.8, 0.8] {
            let at = p + s * Vec2(x, -0.4)
            let wheel = addBody(BodyDef(position: at))
            addShape(wheel, .circle(radius: s * 0.32), def)
            var j = JointDef.wheel(self, chassis, wheel, at: at, axis: Vec2(0, 1), hertz: 4, dampingRatio: 0.7)
            j.enableLimit = true; j.lowerLimit = -0.2 * s; j.upperLimit = 0.2 * s
            car.wheels.append(wheel)
            car.motorJoints.append(addJoint(j))
        }
        // Enough to climb a steep hill without lifting the front wheel.
        car.torque = 0.35 * mass(chassis) * 9.81 * 0.32 * s
        car.topWheelSpeed = 40 / s.squareRoot()
        return car
    }

    /// A negative filter group of its own for each assembly, named after its first body.
    private func assemblyGroup(_ first: BodyID) -> Int32 { -(1 << 24) - first.index }
}
