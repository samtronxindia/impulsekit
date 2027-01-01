extension World {
    // MARK: Handles

    func bodyID(_ i: Int32) -> BodyID { BodyID(index: i, generation: bodies[i].generation) }
    func shapeID(_ i: Int32) -> ShapeID { ShapeID(index: i, generation: shapes[i].generation) }

    public func isValid(_ id: BodyID) -> Bool {
        id.index >= 0 && id.index < bodies.count && bodies[id.index].isAlive && bodies[id.index].generation == id.generation
    }
    public func isValid(_ id: ShapeID) -> Bool {
        id.index >= 0 && id.index < shapes.count && shapes[id.index].isAlive && shapes[id.index].generation == id.generation
    }

    // MARK: Creating and removing

    public func addBody(_ def: BodyDef = BodyDef()) -> BodyID {
        let i: Int32
        if freeBodies.count > 0 {
            i = freeBodies[freeBodies.count - 1]; freeBodies.removeLast()
        } else {
            i = Int32(bodies.count)
            bodies.append(Body())
        }
        var b = Body()
        b.generation = bodies[i].generation &+ 1 // Handles to the slot's former owner go stale.
        b.isAlive = true
        b.type = def.type
        b.center = def.position
        b.q = Rot(def.angle)
        if def.type != .fixed {
            b.linearVelocity = def.linearVelocity
            b.angularVelocity = def.angularVelocity
        }
        b.linearDamping = max(0, def.linearDamping)
        b.angularDamping = max(0, def.angularDamping)
        b.gravityScale = def.gravityScale
        b.fixedRotation = def.fixedRotation
        b.allowSleep = def.allowSleep
        b.isBullet = def.isBullet
        b.userData = def.userData
        b.center0 = b.center
        b.q0 = b.q
        bodies[i] = b
        updateMass(i)
        if def.type != .fixed { addToAwake(i) }
        return bodyID(i)
    }

    /// Also removes its shapes and joints, and wakes what it touched.
    public func removeBody(_ id: BodyID) {
        guard isValid(id) else { return }
        let i = id.index
        wakeBody(i)
        removeJoints(ofBody: i)
        destroyContacts(ofBody: i)
        var s = bodies[i].shapeHead
        while s != K.nullIndex {
            let next = shapes[s].next
            freeShape(s)
            s = next
        }
        removeFromAwake(i)
        bodies[i].isAlive = false
        bodies[i].type = .fixed
        bodies[i].shapeHead = K.nullIndex
        bodies[i].invMass = 0
        bodies[i].invInertia = 0
        freeBodies.append(i)
    }

    /// Updates the body's mass from its shapes.
    @discardableResult public func addShape(_ body: BodyID, _ geometry: ConvexShape, _ def: ShapeDef = ShapeDef()) -> ShapeID {
        guard isValid(body), geometry.count > 0 else { return ShapeID(index: K.nullIndex, generation: 0) }
        let i: Int32
        if freeShapes.count > 0 {
            i = freeShapes[freeShapes.count - 1]; freeShapes.removeLast()
        } else {
            i = Int32(shapes.count)
            shapes.append(Shape())
        }
        var s = Shape()
        s.generation = shapes[i].generation &+ 1
        s.isAlive = true
        s.geometry = geometry
        s.body = body.index
        s.density = max(0, def.density)
        s.friction = max(0, def.friction)
        s.restitution = max(0, def.restitution)
        s.isSensor = def.isSensor
        s.filter = def.filter
        s.userData = def.userData
        s.next = bodies[body.index].shapeHead
        shapes[i] = s
        bodies[body.index].shapeHead = i
        createProxy(i)
        updateMass(body.index)
        wakeBody(body.index)
        return shapeID(i)
    }

    public func removeShape(_ id: ShapeID) {
        guard isValid(id) else { return }
        let i = id.index, body = shapes[i].body
        wakeBody(body)
        var link = bodies[body].contactHead
        while link != K.nullIndex {
            let index = link >> 1
            link = contacts.next(link)
            if contacts.all[index].shapeA == i || contacts.all[index].shapeB == i { destroyContact(index) }
        }
        if bodies[body].shapeHead == i {
            bodies[body].shapeHead = shapes[i].next
        } else {
            var s = bodies[body].shapeHead
            while shapes[s].next != i { s = shapes[s].next }
            shapes[s].next = shapes[i].next
        }
        freeShape(i)
        updateMass(body)
    }

    private func freeShape(_ i: Int32) {
        broadPhase.destroyProxy(shapes[i].proxy)
        shapes[i].proxy = K.nullIndex
        shapes[i].isAlive = false
        freeShapes.append(i)
    }

    private func destroyContacts(ofBody i: Int32) {
        while bodies[i].contactHead != K.nullIndex { destroyContact(bodies[i].contactHead >> 1) }
    }

    // MARK: Reading. Stale handles give zero.

    public func type(_ id: BodyID) -> BodyType { isValid(id) ? bodies[id.index].type : .fixed }
    /// Placement of the body's origin.
    public func transform(_ id: BodyID) -> Transform { isValid(id) ? bodies[id.index].transform : .identity }
    /// Center of mass, world.
    public func center(_ id: BodyID) -> Vec2 { isValid(id) ? bodies[id.index].center : .zero }
    /// Zero for fixed and kinematic bodies.
    public func mass(_ id: BodyID) -> Float { isValid(id) ? bodies[id.index].mass : 0 }
    /// About the center of mass, kg·m².
    public func inertia(_ id: BodyID) -> Float { isValid(id) ? bodies[id.index].inertia : 0 }
    public func linearVelocity(_ id: BodyID) -> Vec2 { isValid(id) ? bodies[id.index].linearVelocity : .zero }
    public func angularVelocity(_ id: BodyID) -> Float { isValid(id) ? bodies[id.index].angularVelocity : 0 }
    public func isAwake(_ id: BodyID) -> Bool { isValid(id) && bodies[id.index].isAwake }
    public func userData(_ id: BodyID) -> UInt64 { isValid(id) ? bodies[id.index].userData : 0 }
    public func body(of shape: ShapeID) -> BodyID {
        isValid(shape) ? bodyID(shapes[shape.index].body) : BodyID(index: K.nullIndex, generation: 0)
    }
    /// Joules: linear plus angular.
    public func kineticEnergy() -> Float {
        var e: Float = 0
        for i in 0..<awakeBodies.count {
            let b = bodies[awakeBodies[i]]
            e += 0.5 * (b.mass * b.linearVelocity.lengthSquared + b.inertia * b.angularVelocity * b.angularVelocity)
        }
        return e
    }

    // MARK: Changing. All of these wake the body; stale handles do nothing.

    public func wake(_ id: BodyID) { if isValid(id) { wakeBody(id.index) } }

    public func setType(_ id: BodyID, _ type: BodyType) {
        guard isValid(id), bodies[id.index].type != type else { return }
        let i = id.index
        wakeBody(i)
        // Which contacts may exist depends on the type, so let the broad phase start over.
        destroyContacts(ofBody: i)
        bodies[i].type = type
        if type == .fixed {
            removeFromAwake(i)
            bodies[i].linearVelocity = .zero
            bodies[i].angularVelocity = 0
            bodies[i].deltaPosition = .zero
            bodies[i].deltaRotation = .identity
        } else if !bodies[i].isAwake {
            addToAwake(i)
        }
        bodies[i].force = .zero
        bodies[i].torque = 0
        updateMass(i)
        recreateProxies(i)
        wakeBody(i)
    }

    /// Teleports. Prefer velocities for motion.
    public func setTransform(_ id: BodyID, position: Vec2, angle: Float) {
        guard isValid(id), position.x.isFinite, position.y.isFinite, angle.isFinite else { return }
        let i = id.index
        wakeBody(i)
        bodies[i].q = Rot(angle)
        bodies[i].center = position + bodies[i].q.rotate(bodies[i].localCenter)
        bodies[i].q0 = bodies[i].q
        bodies[i].center0 = bodies[i].center
        bodies[i].deltaPosition = .zero
        bodies[i].deltaRotation = .identity
        updateBoxes(i)
    }
    public func setLinearVelocity(_ id: BodyID, _ v: Vec2) {
        guard isValid(id), bodies[id.index].type != .fixed, v.x.isFinite, v.y.isFinite else { return }
        wakeBody(id.index)
        bodies[id.index].linearVelocity = v
    }
    public func setAngularVelocity(_ id: BodyID, _ w: Float) {
        guard isValid(id), bodies[id.index].type != .fixed, w.isFinite else { return }
        wakeBody(id.index)
        bodies[id.index].angularVelocity = w
    }
    /// Forces act during the next step, then clear. `at` is a world point; nil means the center of mass.
    public func applyForce(_ id: BodyID, _ force: Vec2, at point: Vec2? = nil) {
        guard isValid(id), bodies[id.index].type == .dynamic, force.x.isFinite, force.y.isFinite else { return }
        wakeBody(id.index)
        bodies[id.index].force += force
        if let point { bodies[id.index].torque += (point - bodies[id.index].center).cross(force) }
    }
    public func applyTorque(_ id: BodyID, _ torque: Float) {
        guard isValid(id), bodies[id.index].type == .dynamic, torque.isFinite else { return }
        wakeBody(id.index)
        bodies[id.index].torque += torque
    }
    /// Changes the velocity at once, by impulse / mass.
    public func applyImpulse(_ id: BodyID, _ impulse: Vec2, at point: Vec2? = nil) {
        guard isValid(id), bodies[id.index].type == .dynamic, impulse.x.isFinite, impulse.y.isFinite else { return }
        wakeBody(id.index)
        let center = bodies[id.index].center
        bodies[id.index].applyImpulse(impulse, atOffset: (point ?? center) - center)
    }
    public func applyAngularImpulse(_ id: BodyID, _ impulse: Float) {
        guard isValid(id), bodies[id.index].type == .dynamic, impulse.isFinite else { return }
        wakeBody(id.index)
        bodies[id.index].angularVelocity += bodies[id.index].invInertia * impulse
    }

    // MARK: Mass

    /// Works out the body's mass from its shapes and its fuel. The center of mass moves, the
    /// body's origin does not.
    func updateMass(_ i: Int32) {
        let b = bodies.ptr + Int(i)
        let origin = b.pointee.transform.p, oldCenter = b.pointee.center
        let m = massData(i)
        setMass(i, m.mass, m.inertia)
        b.pointee.localCenter = m.center
        b.pointee.center = origin + b.pointee.q.rotate(m.center)
        b.pointee.center0 = b.pointee.center
        // The same motion, as seen from the new center.
        b.pointee.linearVelocity += cross(b.pointee.angularVelocity, b.pointee.center - oldCenter)
        updateExtents(i)
    }

    /// Sums the shapes' masses and adds the fuel. The center is in the body's frame, and the
    /// inertia is about it.
    ///
    /// A dynamic body without any mass gets 1 kg, so that it still falls and can be pushed.
    func massData(_ i: Int32) -> MassData {
        let b = bodies.ptr + Int(i)
        var mass: Float = 0, inertia: Float = 0, weighted = Vec2.zero
        if b.pointee.type == .dynamic {
            var s = b.pointee.shapeHead
            while s != K.nullIndex {
                if !shapes[s].isSensor && shapes[s].density > 0 {
                    let m = shapes[s].geometry.massData(density: shapes[s].density)
                    mass += m.mass
                    weighted += m.mass * m.center
                    // Parallel axis theorem: moves each shape's inertia to the body's origin.
                    inertia += m.inertia + m.mass * m.center.lengthSquared
                }
                s = shapes[s].next
            }
        }
        let local = mass > 0 ? weighted / mass : .zero
        inertia = max(0, inertia - mass * local.lengthSquared) // And back to the center of mass.
        if mass <= 0 && b.pointee.type == .dynamic { mass = 1 }
        let dry = MassData(mass: mass, center: local, inertia: inertia)
        guard b.pointee.fuel > 0, b.pointee.type == .dynamic else { return dry }
        return dry.adding(fuel: b.pointee.fuel, at: b.pointee.fuelPoint)
    }

    func setMass(_ i: Int32, _ mass: Float, _ inertia: Float) {
        let b = bodies.ptr + Int(i)
        b.pointee.mass = mass
        b.pointee.inertia = inertia
        b.pointee.invMass = mass > 0 ? 1 / mass : 0
        b.pointee.invInertia = inertia > 0 && !b.pointee.fixedRotation ? 1 / inertia : 0
    }

    /// Measures how near and how far the surface is from the center of mass.
    func updateExtents(_ i: Int32) {
        let b = bodies.ptr + Int(i), local = b.pointee.localCenter
        var near = Float.infinity, far: Float = 0
        var s = b.pointee.shapeHead
        while s != K.nullIndex {
            let g = shapes[s].geometry
            near = min(near, g.innerRadius)
            for k in 0..<Int(g.count) { far = max(far, (g.point(k) - local).length + g.radius) }
            s = shapes[s].next
        }
        b.pointee.minExtent = near.isFinite ? near : 0
        b.pointee.maxExtent = far
    }

    // MARK: Boxes in the broad phase

    /// Moving shapes get padding, so that small motions need no tree update. Small shapes get
    /// less, or a heap of them would be full of near misses.
    @inline(__always) private func padding(_ s: Int32) -> Float {
        if bodies[shapes[s].body].type == .fixed { return 0 }
        let e = shapes[s].aabb.extents
        return min(K.aabbMargin, max(2 * K.speculativeDistance, 0.25 * max(e.x, e.y)))
    }
    func createProxy(_ s: Int32) {
        let box = shapes[s].geometry.aabb(bodies[shapes[s].body].transform)
        shapes[s].aabb = box
        let margin = padding(s)
        shapes[s].paddedBox = box.expanded(by: margin)
        shapes[s].proxy = broadPhase.createProxy(box, margin: margin, shape: s)
    }
    /// Makes the broad phase report the body's pairs afresh.
    func recreateProxies(_ body: Int32) {
        var s = bodies[body].shapeHead
        while s != K.nullIndex {
            broadPhase.destroyProxy(shapes[s].proxy)
            createProxy(s)
            s = shapes[s].next
        }
    }
    /// Stores the tight box `aabb`, padded, in the tree.
    func moveProxy(_ s: Int32) {
        let margin = padding(s)
        shapes[s].paddedBox = shapes[s].aabb.expanded(by: margin)
        broadPhase.moveProxy(shapes[s].proxy, to: shapes[s].aabb, margin: margin)
    }
    /// Brings the boxes up to date with the body's placement. `swept` covers this step's whole path.
    func updateBoxes(_ body: Int32, swept: Bool = false) {
        let b = bodies[body], xf = b.transform
        var s = b.shapeHead
        while s != K.nullIndex {
            var box = shapes[s].geometry.aabb(xf)
            if swept { box = box.union(shapes[s].geometry.aabb(Transform(p: b.center0 - b.q0.rotate(b.localCenter), q: b.q0))) }
            shapes[s].aabb = box
            if !shapes[s].paddedBox.contains(box) { moveProxy(s) }
            s = shapes[s].next
        }
    }
}
