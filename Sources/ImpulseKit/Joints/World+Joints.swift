extension World {
    // MARK: Adding and removing

    /// Connects two bodies and wakes them. Returns a handle that is not valid when either body
    /// does not exist or both are the same.
    @discardableResult public func addJoint(_ def: JointDef) -> JointID {
        guard let a = jointBody(def.bodyA), let b = jointBody(def.bodyB), a != b else {
            return JointID(index: K.nullIndex, generation: 0)
        }
        var j = Joint()
        j.kind = def.kind
        j.isAlive = true
        j.collideConnected = def.collideConnected || def.kind == .mouse
        j.bodyA = a; j.bodyB = b
        j.localAnchorA = def.localAnchorA; j.localAnchorB = def.localAnchorB
        let axis = def.localAxisA.normalized
        j.localAxisA = axis == .zero ? Vec2(1, 0) : axis
        j.referenceAngle = def.referenceAngle
        j.setSpring(hertz: def.kind == .mouse && def.springHertz <= 0 ? 5 : def.springHertz, dampingRatio: def.dampingRatio)
        j.enableLimit = def.enableLimit && def.kind != .weld && def.kind != .mouse
        j.lowerLimit = min(def.lowerLimit, def.upperLimit)
        j.upperLimit = max(def.lowerLimit, def.upperLimit)
        j.enableMotor = def.enableMotor
        j.motorSpeed = def.motorSpeed
        j.maxMotorForce = max(def.maxMotorForce, 0)
        j.target = def.target
        j.maxForce = max(def.maxForce, 0)
        j.breakForce = def.breakForce
        j.userData = def.userData
        if def.kind == .distance { j.setLength(def.length) }
        j.angle = j.relativeAngle(bodies[a].q, bodies[b].q, near: 0)
        j.axis = bodies[a].q.rotate(j.localAxisA)

        // Reuse a free slot if there is one. Its generation was raised when it was freed.
        let index: Int32
        if freeJoint != K.nullIndex {
            index = freeJoint
            freeJoint = joints[index].nextA
            j.generation = joints[index].generation
        } else {
            index = Int32(joints.count)
            joints.append(j)
        }
        j.nextA = bodies[a].jointHead
        j.nextB = bodies[b].jointHead
        joints[index] = j
        bodies[a].jointHead = index << 1
        bodies[b].jointHead = index << 1 | 1
        jointCount += 1
        wakeJointBodies(index)
        if !j.collideConnected { destroyContacts(between: a, b) }
        return JointID(index: index, generation: j.generation)
    }

    public func removeJoint(_ id: JointID) {
        guard isValid(id) else { return }
        let j = joints[id.index]
        removeJoint(at: id.index)
        if !j.collideConnected { refilter(j.bodyA, j.bodyB) }
    }

    public func isValid(_ id: JointID) -> Bool {
        id.index >= 0 && id.index < joints.count && joints[id.index].isAlive && joints[id.index].generation == id.generation
    }

    private func removeJoint(at index: Int32) {
        wakeJointBodies(index)
        unlinkJoint(index << 1, from: joints[index].bodyA)
        unlinkJoint(index << 1 | 1, from: joints[index].bodyB)
        joints[index].isAlive = false
        joints[index].generation &+= 1
        joints[index].nextA = freeJoint
        freeJoint = index
        jointCount -= 1
    }

    // MARK: Body lists

    /// The link after `link`, which is (joint << 1 | side).
    @inline(__always) func nextJointLink(_ link: Int32) -> Int32 {
        link & 1 == 0 ? joints[link >> 1].nextA : joints[link >> 1].nextB
    }

    private func unlinkJoint(_ link: Int32, from body: Int32) {
        let next = nextJointLink(link)
        if bodies[body].jointHead == link { bodies[body].jointHead = next; return }
        var l = bodies[body].jointHead
        while nextJointLink(l) != link { l = nextJointLink(l) }
        if l & 1 == 0 { joints[l >> 1].nextA = next } else { joints[l >> 1].nextB = next }
    }

    /// Called by `removeBody`.
    func removeJoints(ofBody index: Int32) {
        while bodies[index].jointHead != K.nullIndex { removeJoint(at: bodies[index].jointHead >> 1) }
    }

    /// Whether a `collideConnected == false` joint links the two bodies.
    func jointForbidsCollision(_ a: Int32, _ b: Int32) -> Bool {
        // Walk both lists in step and stop at the end of the shorter one: either list
        // alone holds every joint the two share. A ground body may have thousands.
        var la = bodies[a].jointHead, lb = bodies[b].jointHead
        while la != K.nullIndex && lb != K.nullIndex {
            if forbids(la, b) || forbids(lb, a) { return true }
            la = nextJointLink(la); lb = nextJointLink(lb)
        }
        return false
    }
    @inline(__always) private func forbids(_ link: Int32, _ other: Int32) -> Bool {
        let i = link >> 1
        return !joints[i].collideConnected && (link & 1 == 0 ? joints[i].bodyB : joints[i].bodyA) == other
    }

    private func wakeJointBodies(_ index: Int32) {
        let a = joints[index].bodyA, b = joints[index].bodyB
        if bodies[a].type != .fixed { wakeBody(a) }
        if bodies[b].type != .fixed { wakeBody(b) }
    }

    private func jointBody(_ id: BodyID) -> Int32? {
        guard id.index >= 0, id.index < bodies.count, bodies[id.index].isAlive, bodies[id.index].generation == id.generation else { return nil }
        return id.index
    }

    // MARK: Changing. Each wakes both bodies, unless nothing changed.

    /// Moves the point a mouse joint pulls to.
    public func setTarget(_ id: JointID, _ target: Vec2) {
        guard isValid(id), joints[id.index].target != target else { return }
        joints[id.index].target = target
        wakeJointBodies(id.index)
    }
    public func setMotor(_ id: JointID, enabled: Bool, speed: Float, maxForce: Float) {
        guard isValid(id) else { return }
        let j = joints[id.index], maxForce = max(maxForce, 0)
        if j.enableMotor == enabled && j.motorSpeed == speed && j.maxMotorForce == maxForce { return }
        joints[id.index].enableMotor = enabled
        joints[id.index].motorSpeed = speed
        joints[id.index].maxMotorForce = maxForce
        if !enabled { joints[id.index].motorImpulse = 0 }
        wakeJointBodies(id.index)
    }
    /// Zero hertz makes the joint rigid (distance, weld) or removes its spring (the others).
    public func setSpring(_ id: JointID, hertz: Float, dampingRatio: Float) {
        guard isValid(id), joints[id.index].kind != .mouse || hertz > 0 else { return }
        let j = joints[id.index]
        joints[id.index].setSpring(hertz: hertz, dampingRatio: dampingRatio)
        if j.springHertz == joints[id.index].springHertz && j.dampingRatio == joints[id.index].dampingRatio { return }
        joints[id.index].springImpulse = 0
        wakeJointBodies(id.index)
    }
    public func setLimits(_ id: JointID, enabled: Bool, lower: Float, upper: Float) {
        guard isValid(id), joints[id.index].kind != .weld, joints[id.index].kind != .mouse else { return }
        let j = joints[id.index], lo = min(lower, upper), hi = max(lower, upper)
        if j.enableLimit == enabled && j.lowerLimit == lo && j.upperLimit == hi { return }
        joints[id.index].enableLimit = enabled
        joints[id.index].lowerLimit = lo; joints[id.index].upperLimit = hi
        joints[id.index].lowerImpulse = 0; joints[id.index].upperImpulse = 0
        wakeJointBodies(id.index)
    }
    /// Rest length of a distance joint. Change it a little every step for a winch or a muscle.
    public func setLength(_ id: JointID, _ length: Float) {
        guard isValid(id), joints[id.index].kind == .distance, joints[id.index].length != length else { return }
        joints[id.index].setLength(length)
        wakeJointBodies(id.index)
    }

    // MARK: Reading

    /// Nil when the joint no longer exists.
    public func info(_ id: JointID) -> JointInfo? { isValid(id) ? jointInfo(id.index) : nil }

    public func forEachJoint(_ body: (JointID, JointInfo) -> Void) {
        for i in 0..<Int32(joints.count) where joints[i].isAlive {
            body(JointID(index: i, generation: joints[i].generation), jointInfo(i))
        }
    }

    private func jointInfo(_ index: Int32) -> JointInfo {
        let j = joints[index], a = bodies[j.bodyA], b = bodies[j.bodyB]
        let pA = j.kind == .mouse ? j.target : a.transform.apply(j.localAnchorA)
        let pB = b.transform.apply(j.localAnchorB)
        let value: Float
        switch j.kind {
        case .distance, .mouse: value = (pB - pA).length
        case .revolute, .weld: value = j.relativeAngle(a.q, b.q, near: j.angle)
        case .prismatic, .wheel: value = a.q.rotate(j.localAxisA).dot(pB - pA)
        }
        let impulse = j.totalImpulse, perSecond = j.h > 0 ? 1 / j.h : 0
        // A positive impulse pushes the ends apart, as a squeezed rod does.
        let axial = j.kind == .distance ? -(j.linearImpulse.x + j.freeImpulse) * perSecond : 0
        return JointInfo(kind: j.kind, bodyA: BodyID(index: j.bodyA, generation: a.generation), bodyB: BodyID(index: j.bodyB, generation: b.generation),
                         anchorA: pA, anchorB: pB, force: impulse.linear * perSecond, axialForce: axial, torque: impulse.angular * perSecond,
                         value: value, isSpring: j.springHertz > 0)
    }

    // MARK: Breaking

    /// Called by `step` after solving: removes joints past their breakForce and records them in `brokenJoints`.
    /// It compares the strongest substep, so a short jerk counts.
    func breakOverloadedJoints(_ ctx: StepContext) {
        brokenJoints.removeAll(keepingCapacity: true)
        for i in 0..<Int32(joints.count) where joints[i].isAlive && joints[i].isActive {
            if joints[i].peakImpulse * ctx.invH > joints[i].breakForce {
                brokenJoints.append(JointID(index: i, generation: joints[i].generation))
                let j = joints[i]
                removeJoint(at: i)
                if !j.collideConnected { refilter(j.bodyA, j.bodyB) }
            }
        }
    }
}

extension Joint {
    mutating func setSpring(hertz: Float, dampingRatio z: Float) {
        springHertz = max(0, min(hertz, 1e5))
        dampingRatio = max(0, min(z, 1e5))
    }
    mutating func setLength(_ l: Float) {
        // A rigid rod needs a direction to push along, so its length must not vanish.
        length = max(l, springHertz > 0 ? 0 : K.linearSlop)
    }
}

// MARK: - Factories

/// These take world anchors and work out the local ones from the bodies' current placement.
extension JointDef {
    private init(_ kind: Kind, _ world: World, _ a: BodyID, _ b: BodyID, _ pa: Vec2, _ pb: Vec2) {
        self.init(kind: kind, bodyA: a, bodyB: b)
        guard world.isValid(a), world.isValid(b) else { return }
        let ta = world.transform(a), tb = world.transform(b)
        localAnchorA = ta.unapply(pa)
        localAnchorB = tb.unapply(pb)
        referenceAngle = ta.q.inverseTimes(tb.q).angle
        length = (pb - pa).length
    }
    /// Turns the axis from world to A's frame.
    private mutating func setAxis(_ world: World, _ axis: Vec2) {
        localAxisA = world.isValid(bodyA) ? world.transform(bodyA).q.unrotate(axis) : axis
    }

    public static func hinge(_ world: World, _ a: BodyID, _ b: BodyID, at anchor: Vec2) -> JointDef {
        JointDef(.revolute, world, a, b, anchor, anchor)
    }
    public static func rod(_ world: World, _ a: BodyID, _ b: BodyID, from pa: Vec2, to pb: Vec2) -> JointDef {
        JointDef(.distance, world, a, b, pa, pb)
    }
    public static func spring(_ world: World, _ a: BodyID, _ b: BodyID, from pa: Vec2, to pb: Vec2, hertz: Float, dampingRatio: Float) -> JointDef {
        var d = JointDef(.distance, world, a, b, pa, pb)
        d.springHertz = hertz; d.dampingRatio = dampingRatio
        return d
    }
    /// A massless string: the anchors can come closer, but not farther apart than `maxLength`
    /// (nil means their present distance).
    public static func string(_ world: World, _ a: BodyID, _ b: BodyID, from pa: Vec2, to pb: Vec2, maxLength: Float? = nil) -> JointDef {
        var d = JointDef(.distance, world, a, b, pa, pb)
        d.enableLimit = true; d.upperLimit = maxLength ?? d.length
        return d
    }
    public static func weld(_ world: World, _ a: BodyID, _ b: BodyID, at anchor: Vec2) -> JointDef {
        JointDef(.weld, world, a, b, anchor, anchor)
    }
    public static func slider(_ world: World, _ a: BodyID, _ b: BodyID, at anchor: Vec2, axis: Vec2) -> JointDef {
        var d = JointDef(.prismatic, world, a, b, anchor, anchor)
        d.setAxis(world, axis)
        return d
    }
    /// `a` is the chassis, `b` the wheel.
    public static func wheel(_ world: World, _ a: BodyID, _ b: BodyID, at anchor: Vec2, axis: Vec2, hertz: Float, dampingRatio: Float) -> JointDef {
        var d = JointDef(.wheel, world, a, b, anchor, anchor)
        d.setAxis(world, axis)
        d.springHertz = hertz; d.dampingRatio = dampingRatio
        return d
    }
    public static func drag(_ world: World, ground: BodyID, _ b: BodyID, at point: Vec2, maxForce: Float) -> JointDef {
        var d = JointDef(.mouse, world, ground, b, point, point)
        d.target = point; d.maxForce = maxForce
        d.springHertz = 5; d.dampingRatio = 1
        return d
    }
}
