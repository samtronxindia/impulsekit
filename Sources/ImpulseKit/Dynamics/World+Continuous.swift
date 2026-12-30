// Continuous collision: a step moves bodies in jumps, and a fast one could jump right through a
// wall. Those are swept along their path and stopped at the first hit; the next step's contact
// then sees the full speed and answers with the right impulse. The rest of that one step's
// motion is lost, which nobody sees.

extension World {
    /// Did the body move so far in this step that it could have skipped into or through something?
    @inline(__always)
    static func isFast(_ b: Body) -> Bool {
        // |sin| + 1 - cos: about the angle when small, and still large past a quarter turn.
        let turn = abs(b.deltaRotation.s) + 1 - b.deltaRotation.c
        return b.type == .dynamic
            && b.deltaPosition.length + turn * b.maxExtent > 0.5 * max(b.minExtent, K.linearSlop)
    }

    /// Handles the bodies in `fastBodies`, whose boxes in the tree are still the old ones.
    func solveContinuous() {
        let anyBullet = (0..<fastBodies.count).contains { bodies[fastBodies[$0]].isBullet }
        // Against fixed and kinematic bodies, always.
        for i in 0..<fastBodies.count { sweep(fastBodies[i], againstDynamic: false) }
        // Bullets against moving bodies as well.
        if anyBullet {
            for i in 0..<fastBodies.count { updateBoxes(fastBodies[i], swept: true) }
            for i in 0..<fastBodies.count where bodies[fastBodies[i]].isBullet { sweep(fastBodies[i], againstDynamic: true) }
        }
        for i in 0..<fastBodies.count { updateBoxes(fastBodies[i]) }
        fastBodies.removeAll()
    }

    private func sweep(_ index: Int32, againstDynamic: Bool) {
        let body = bodies[index]
        let motion = Sweep(c0: body.center0, c1: body.center, q0: body.q0, q1: body.q, localCenter: body.localCenter)
        let turn = motion.turn, start = motion.transform(at: 0, turn: 0), end = motion.transform(at: 1, turn: turn)
        var first: Float = 1, struck = K.nullIndex
        var s = body.shapeHead
        while s != K.nullIndex {
            defer { s = shapes[s].next }
            let shape = shapes[s]
            if shape.isSensor { continue }
            // Contacts can handle a slight overlap by themselves. Stopping short for it would make
            // sliding and rolling bodies stutter.
            let harmless = max(2 * K.linearSlop, 0.25 * shape.geometry.innerRadius)
            var path = shape.geometry.aabb(start).union(shape.geometry.aabb(end))
            if abs(turn) > 0.3 { // Halfway through a turn it may stick out farther than at either end.
                path = path.union(AABB(lower: pointwiseMin(motion.c0, motion.c1), upper: pointwiseMax(motion.c0, motion.c1)).expanded(by: body.maxExtent))
            }
            broadPhase.query(path) { o in
                let other = self.shapes[o], otherBody = self.bodies[other.body]
                guard other.body != index, !other.isSensor,
                      (otherBody.type == .dynamic) == againstDynamic,
                      shape.filter.collides(with: other.filter) else { return true }
                if body.jointHead != K.nullIndex && otherBody.jointHead != K.nullIndex
                    && self.jointForbidsCollision(index, other.body) { return true }

                // A fast dynamic body is still on its way; all others are where they will end up.
                var otherMotion = Sweep(c0: otherBody.center, c1: otherBody.center, q0: otherBody.q, q1: otherBody.q, localCenter: otherBody.localCenter)
                let bothMove = againstDynamic && World.isFast(otherBody)
                if bothMove { otherMotion.c0 = otherBody.center0; otherMotion.q0 = otherBody.q0 }

                var t = timeOfImpact(other.geometry, otherMotion, shape.geometry, motion, allowedOverlap: harmless)
                if t >= 1 {
                    // Fine, unless it was that deep from the start. Then it may not get much deeper.
                    let m = collide(other.geometry, otherMotion.transform(at: 0, turn: 0), shape.geometry, start, speculativeDistance: 0)
                    if m.count == 0 { return true }
                    let overlap = -min(m.p0.separation, m.count > 1 ? m.p1.separation : 0)
                    if overlap < harmless - K.linearSlop { return true }
                    t = timeOfImpact(other.geometry, otherMotion, shape.geometry, motion, allowedOverlap: overlap + harmless)
                    if t >= 1 { return true }
                } else {
                    // On its way through. Stop where it first touches, or if it touched from the
                    // start (say a rod on its tip, swinging down) where that gets too deep.
                    let touch = timeOfImpact(other.geometry, otherMotion, shape.geometry, motion)
                    if touch < 1 { t = touch }
                }
                if t > 0 && t < first { first = t; struck = bothMove ? other.body : K.nullIndex }
                return true
            }
        }
        if first < 1 {
            rewind(index, to: first)
            if struck != K.nullIndex { rewind(struck, to: first) }
        }
    }

    private func rewind(_ index: Int32, to t: Float) {
        let b = bodies.ptr + Int(index)
        let s = Sweep(c0: b.pointee.center0, c1: b.pointee.center, q0: b.pointee.q0, q1: b.pointee.q, localCenter: b.pointee.localCenter)
        b.pointee.center = s.c0 + t * (s.c1 - s.c0)
        b.pointee.q = s.transform(at: t, turn: s.turn).q
        b.pointee.deltaPosition = b.pointee.center - b.pointee.center0
        b.pointee.deltaRotation = b.pointee.q0.inverseTimes(b.pointee.q)
    }
}
