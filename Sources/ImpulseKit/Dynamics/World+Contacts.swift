// Contact life cycle: made when padded boxes start to overlap, refreshed every step while
// awake, destroyed when the boxes part.

extension World {
    /// Broad phase: turns newly overlapping boxes into contacts.
    func createContacts() {
        broadPhase.updatePairs { [unowned self] a, b in self.createContact(min(a, b), max(a, b)) }
    }

    private func createContact(_ a: Int32, _ b: Int32) {
        let bodyA = shapes[a].body, bodyB = shapes[b].body
        guard bodyA != bodyB,
              bodies[bodyA].type == .dynamic || bodies[bodyB].type == .dynamic,
              shapes[a].filter.collides(with: shapes[b].filter),
              !(shapes[a].isSensor && shapes[b].isSensor),
              !contacts.contains(a, b) else { return }
        if bodies[bodyA].jointHead != K.nullIndex && bodies[bodyB].jointHead != K.nullIndex
            && jointForbidsCollision(bodyA, bodyB) { return }

        var c = Contact()
        c.shapeA = a; c.shapeB = b
        c.bodyA = bodyA; c.bodyB = bodyB
        // The geometric mean lets one slippery surface win; the maximum lets one bouncy one win.
        c.friction = (shapes[a].friction * shapes[b].friction).squareRoot()
        c.restitution = max(shapes[a].restitution, shapes[b].restitution)
        c.isSensor = shapes[a].isSensor || shapes[b].isSensor
        let index = contacts.create(c, bodies.ptr)
        // Something new next to a sleeper: wake it, or the contact would never be looked at.
        if !bodies[bodyA].isSimulated && !bodies[bodyB].isSimulated {
            wakeBody(bodies[bodyA].type == .dynamic ? bodyA : bodyB)
        }
        contacts.setAwake(index, true)
    }

    /// Narrow phase: computes where each pair touches, on several cores.
    ///
    /// The parallel part writes only to the contact it is working on. Everything that touches
    /// shared state (events, waking, destroying) follows serially, so order never depends on threads.
    func updateContacts(_ dt: Float) {
        let all = contacts.all.ptr, awake = contacts.awake.ptr
        let bodies = bodies.ptr, shapes = shapes.ptr
        parallelFor(contacts.awake.count, grain: 64, enabled: multithreaded) { range in
            for i in range { World.refresh(&all[Int(awake[i])], bodies, shapes, dt) }
        }

        for i in 0..<contacts.awake.count { dropSeam(contacts.awake[i]) }

        // Backwards, because destroying moves the last entry into the gap.
        var i = contacts.awake.count
        while i > 0 {
            i -= 1
            let index = contacts.awake[i]
            let c = contacts.all.ptr + Int(index)
            if !self.shapes[c.pointee.shapeA].paddedBox.overlaps(self.shapes[c.pointee.shapeB].paddedBox) {
                destroyContact(index)
            } else if c.pointee.isSensor {
                let touches = c.pointee.manifold.count > 0
                if touches != c.pointee.isTouching {
                    c.pointee.isTouching = touches
                    contactEvents.append(event(touches ? .sensorBegin : .sensorEnd, c.pointee))
                }
            } else if c.pointee.manifold.count == 0 {
                if c.pointee.isTouching {
                    c.pointee.isTouching = false
                    contactEvents.append(event(.end, c.pointee))
                }
            } else {
                // Wakes sleepers that were just reached. Their own contacts join the list with
                // manifolds from when they fell asleep; nothing has moved since, so those hold.
                if self.bodies[c.pointee.bodyA].type == .dynamic && !self.bodies[c.pointee.bodyA].isAwake { wakeBody(c.pointee.bodyA) }
                if self.bodies[c.pointee.bodyB].type == .dynamic && !self.bodies[c.pointee.bodyB].isAwake { wakeBody(c.pointee.bodyB) }
            }
        }
    }

    /// Refreshes one manifold and carries impulses over from last step for warm starting.
    @inline(__always)
    private static func refresh(_ c: inout Contact, _ bodies: UnsafeMutablePointer<Body>, _ shapes: UnsafeMutablePointer<Shape>, _ dt: Float) {
        let a = shapes + Int(c.shapeA), b = shapes + Int(c.shapeB)
        let margin = c.isSensor ? 0 : K.speculativeDistance
        guard a.pointee.aabb.expanded(by: margin).overlaps(b.pointee.aabb) else {
            c.manifold.count = 0
            return
        }
        let bodyA = bodies + Int(c.bodyA), bodyB = bodies + Int(c.bodyB)
        // A fast rod that touches with one tip can swing its other tip through a thin wall within
        // this step. So once one point is near, also take in every point that could arrive in time.
        // Only then: a wide margin for all would let bodies trip over corners they fly past.
        let reach = c.isSensor ? 0 : 2 * dt * (bodyA.pointee.topSpeed + bodyB.pointee.topSpeed)
        var m = collide(a.pointee.geometry, bodyA.pointee.transform, b.pointee.geometry, bodyB.pointee.transform, speculativeDistance: max(margin, reach))
        if reach > margin && m.count > 0 && m.p0.separation > margin && (m.count == 1 || m.p1.separation > margin) { m.count = 0 }
        carryOver(&m.p0, from: c.manifold, bodyA.pointee.center, bodyB.pointee.center)
        carryOver(&m.p1, from: c.manifold, bodyA.pointee.center, bodyB.pointee.center)
        c.manifold = m
    }

    @inline(__always)
    private static func carryOver(_ p: inout ManifoldPoint, from old: Manifold, _ centerA: Vec2, _ centerB: Vec2) {
        p.anchorA = p.point - centerA
        p.anchorB = p.point - centerB
        if old.count > 0 && old.p0.id == p.id {
            p.normalImpulse = old.p0.normalImpulse; p.tangentImpulse = old.p0.tangentImpulse; p.persisted = true
        } else if old.count > 1 && old.p1.id == p.id {
            p.normalImpulse = old.p1.normalImpulse; p.tangentImpulse = old.p1.tangentImpulse; p.persisted = true
        }
    }

    /// Removes bumps between floor pieces that lie flush.
    ///
    /// Each pair of shapes is tested on its own, so what slides over a row of tiles also collides
    /// with the edge of the next tile, though that edge is hidden. A contact is such a bump if another
    /// contact of the same shape shows a surface that the whole tile lies behind. The shape is
    /// convex and lies in front of that surface, so the tile has nothing that it could catch on.
    private func dropSeam(_ index: Int32) {
        let c = contacts.all.ptr + Int(index)
        if c.pointee.manifold.count == 0 || c.pointee.isSensor { return }
        let side: Int32
        if bodies[c.pointee.bodyA].type != .dynamic { side = 1 } else if bodies[c.pointee.bodyB].type != .dynamic { side = 0 } else { return }
        let body = side == 1 ? c.pointee.bodyB : c.pointee.bodyA
        let shape = side == 1 ? c.pointee.shapeB : c.pointee.shapeA
        let normal = side == 1 ? c.pointee.manifold.normal : -c.pointee.manifold.normal // Toward the body.

        var link = bodies[body].contactHead
        while link != K.nullIndex {
            defer { link = contacts.next(link) }
            let o = contacts.all.ptr + Int(link >> 1)
            if link >> 1 == index || o.pointee.manifold.count == 0 || o.pointee.isSensor { continue }
            let otherSide = link & 1
            if (otherSide == 1 ? o.pointee.shapeB : o.pointee.shapeA) != shape { continue }
            if bodies[otherSide == 1 ? o.pointee.bodyA : o.pointee.bodyB].type == .dynamic { continue }
            let up = otherSide == 1 ? o.pointee.manifold.normal : -o.pointee.manifold.normal
            if up.dot(normal) > 0.9999 { continue }
            let tile = shapes.ptr + Int(side == 1 ? c.pointee.shapeA : c.pointee.shapeB)
            let xf = bodies[tile.pointee.body].transform, p = o.pointee.manifold.p0
            let surface = p.point - 0.5 * p.separation * up
            var isBehind = true
            for k in 0..<Int(tile.pointee.geometry.count) {
                let v = xf.apply(tile.pointee.geometry.point(k)) - surface
                // The normal may be a little off, which matters more the farther away the vertex is.
                if v.dot(up) + tile.pointee.geometry.radius > K.linearSlop + 0.01 * v.length { isBehind = false; break }
            }
            if isBehind { c.pointee.manifold.count = 0; return }
        }
    }

    /// Reports the end of a touch, whether the shapes parted or one was removed.
    func destroyContact(_ index: Int32) {
        let c = contacts.all[index]
        if c.isTouching {
            let e = event(c.isSensor ? .sensorEnd : .end, c)
            if isStepping { contactEvents.append(e) } else { pendingEvents.append(e) }
        }
        contacts.destroy(index, bodies.ptr)
    }

    /// Begin and hit events. After the solve, because only then is it known whether a contact
    /// that was close really met: did it carry an impulse?
    func reportTouches() {
        for i in 0..<contacts.awake.count {
            let c = contacts.all.ptr + Int(contacts.awake[i])
            if c.pointee.isSensor || c.pointee.manifold.count == 0 { continue }
            var touches = false, speed: Float = 0, at = 0
            for k in 0..<Int(c.pointee.manifold.count) {
                let p = k == 0 ? c.pointee.manifold.p0 : c.pointee.manifold.p1
                if p.separation <= 0 || p.maxNormalImpulse > 0 { touches = true }
                if p.maxNormalImpulse > 0 && -p.normalVelocity > speed { speed = -p.normalVelocity; at = k }
            }
            if touches && !c.pointee.isTouching {
                c.pointee.isTouching = true
                var e = event(.begin, c.pointee)
                e.point = c.pointee.manifold[at].point; e.normal = c.pointee.manifold.normal
                contactEvents.append(e)
            }
            if speed > hitSpeedThreshold {
                var e = event(.hit, c.pointee)
                e.point = c.pointee.manifold[at].point; e.normal = c.pointee.manifold.normal; e.speed = speed
                contactEvents.append(e)
            }
        }
    }

    private func event(_ kind: ContactEvent.Kind, _ c: Contact) -> ContactEvent {
        ContactEvent(kind: kind, shapeA: shapeID(c.shapeA), shapeB: shapeID(c.shapeB))
    }

    /// Call when a joint starts to forbid collision between two bodies.
    func destroyContacts(between bodyA: Int32, _ bodyB: Int32) {
        // Not the ground's list, which may be long.
        let (body, other) = bodies[bodyA].type == .fixed ? (bodyB, bodyA) : (bodyA, bodyB)
        var link = bodies[body].contactHead
        while link != K.nullIndex {
            let index = link >> 1
            link = contacts.next(link)
            let c = contacts.all[index]
            if c.bodyA == other || c.bodyB == other { destroyContact(index) }
        }
    }
    /// Call when two bodies may collide again. The broad phase only reports what moves, so it has
    /// to be told to look at them afresh.
    func refilter(_ bodyA: Int32, _ bodyB: Int32) {
        recreateProxies(bodies[bodyA].type == .fixed ? bodyB : bodyA)
    }

    func info(_ c: Contact) -> ContactInfo {
        ContactInfo(shapeA: shapeID(c.shapeA), shapeB: shapeID(c.shapeB), bodyA: bodyID(c.bodyA), bodyB: bodyID(c.bodyB), manifold: c.manifold)
    }
    /// Touching contacts only.
    public func forEachContact(_ body: (ContactInfo) -> Void) {
        for i in 0..<contacts.all.count {
            let c = contacts.all[i]
            if c.shapeA != K.nullIndex && c.isTouching && !c.isSensor { body(info(c)) }
        }
    }
}
