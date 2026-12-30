// Sleeping: a pile at rest is taken out of the simulation until something disturbs it.
//
// Bodies that touch or are joined form an island and must sleep together, since a sleeping body
// cannot react to an awake neighbour. Fixed and kinematic bodies do not connect islands;
// otherwise everything on the same ground would be one.

extension World {
    /// Also wakes everything touching or joined to it. Index form for joints and fluid.
    ///
    /// On a body that is already awake this restarts the countdown to sleep. On a fixed body it
    /// wakes whatever rests on it.
    func wakeBody(_ index: Int32) {
        guard bodies[index].isAlive else { return }
        if bodies[index].type != .dynamic { wakeNeighbours(index) }
        if bodies[index].type == .fixed { return }
        if bodies[index].isAwake { bodies[index].sleepTime = 0; return }
        // A sleeping island is a ring of bodies, so waking all of it is one lap.
        var i = index
        repeat {
            let next = bodies[i].island
            addToAwake(i)
            i = next
        } while i != index && i != K.nullIndex
    }

    private func wakeNeighbours(_ index: Int32) {
        var link = bodies[index].contactHead
        while link != K.nullIndex {
            let c = contacts.all[link >> 1]
            let other = link & 1 == 0 ? c.bodyB : c.bodyA
            if bodies[other].type == .dynamic && c.manifold.count > 0 { wakeBody(other) }
            link = contacts.next(link)
        }
        link = bodies[index].jointHead
        while link != K.nullIndex {
            let j = joints[link >> 1]
            let other = link & 1 == 0 ? j.bodyB : j.bodyA
            if bodies[other].type == .dynamic { wakeBody(other) }
            link = link & 1 == 0 ? j.nextA : j.nextB
        }
    }

    func addToAwake(_ index: Int32) {
        bodies[index].isAwake = true
        bodies[index].sleepTime = 0
        bodies[index].island = index
        bodies[index].deltaPosition = .zero
        bodies[index].deltaRotation = .identity
        bodies[index].center0 = bodies[index].center
        bodies[index].q0 = bodies[index].q
        bodies[index].awakeSlot = Int32(awakeBodies.count)
        awakeBodies.append(index)
        var link = bodies[index].contactHead
        while link != K.nullIndex {
            contacts.setAwake(link >> 1, true)
            link = contacts.next(link)
        }
    }

    /// Takes one body out of the awake list. The caller deals with its contacts.
    func removeFromAwake(_ index: Int32) {
        let slot = bodies[index].awakeSlot
        guard slot != K.nullIndex else { return }
        bodies[index].awakeSlot = K.nullIndex
        bodies[index].isAwake = false
        awakeBodies.swapRemove(Int(slot))
        if Int(slot) < awakeBodies.count { bodies[awakeBodies[slot]].awakeSlot = slot }
    }

    func wakeAll() {
        for i in 0..<bodies.count where bodies[i].isAlive && bodies[i].type == .dynamic && !bodies[i].isAwake {
            wakeBody(Int32(i))
        }
    }

    /// Finds the islands among the awake bodies and puts those to sleep that have been still for
    /// `K.timeToSleep`.
    func updateSleep(_ dt: Float) {
        let b = bodies.ptr, awake = awakeBodies.ptr, n = awakeBodies.count

        // 1. How long has each body been still? At its fastest point, so that spinning counts.
        for i in 0..<n {
            let body = b + Int(awake[i])
            body.pointee.island = awake[i]
            let speed = body.pointee.topSpeed
            let still = body.pointee.type == .kinematic ? speed == 0 : speed < K.sleepSpeed
            body.pointee.sleepTime = still && body.pointee.allowSleep ? body.pointee.sleepTime + dt : 0
        }

        // 2. Union-find: join the two trees at each contact and joint.
        let c = solver.constraints.ptr
        for i in 0..<solver.constraints.count { connect(c[i].bodyA, c[i].bodyB, b) }
        for i in 0..<joints.count where joints[i].isAlive { connect(joints[i].bodyA, joints[i].bodyB, b) }

        // 3. An island is as restless as its most recently moving body. Collected at the root.
        islandRest.resize(n, fill: 0)
        islandHead.resize(n, fill: K.nullIndex)
        let rest = islandRest.ptr, head = islandHead.ptr
        for i in 0..<n { rest[i] = .infinity; head[i] = K.nullIndex }
        var islands = 0, someoneSleeps = false
        for i in 0..<n {
            let root = World.root(awake[i], b)
            if root == awake[i] && b[Int(root)].type == .dynamic { islands += 1 }
            let slot = Int(b[Int(root)].awakeSlot)
            rest[slot] = min(rest[slot], b[Int(awake[i])].sleepTime)
        }
        stats.islands = islands
        guard allowSleep else { return }
        for i in 0..<n where rest[i] != .infinity && rest[i] >= K.timeToSleep { someoneSleeps = true; break }
        guard someoneSleeps else { return }

        // 4. Turn each tired tree into a ring. Roots first: rewriting `island` destroys the forest.
        islandRoot.resize(n, fill: 0)
        for i in 0..<n { islandRoot[i] = b[Int(World.root(awake[i], b))].awakeSlot }
        var kept = 0
        for i in 0..<n {
            let index = awake[i], slot = Int(islandRoot[i])
            let body = b + Int(index)
            if rest[slot] < K.timeToSleep {
                awake[kept] = index
                kept += 1
                continue
            }
            body.pointee.isAwake = false
            body.pointee.awakeSlot = K.nullIndex
            body.pointee.linearVelocity = .zero
            body.pointee.angularVelocity = 0
            if head[slot] == K.nullIndex {
                head[slot] = index
                body.pointee.island = index
            } else {
                body.pointee.island = b[Int(head[slot])].island
                b[Int(head[slot])].island = index
            }
        }
        while awakeBodies.count > kept { awakeBodies.removeLast() }
        for i in 0..<kept { b[Int(awake[i])].awakeSlot = Int32(i) }
        contacts.removeResting(b)
    }

    @inline(__always)
    private func connect(_ i: Int32, _ j: Int32, _ b: UnsafeMutablePointer<Body>) {
        let a = b + Int(i), c = b + Int(j)
        if a.pointee.type == .dynamic && c.pointee.type == .dynamic {
            guard a.pointee.isAwake && c.pointee.isAwake else { return }
            let x = World.root(i, b), y = World.root(j, b)
            // The lower index becomes the root, so the result does not depend on visiting order.
            if x < y { b[Int(y)].island = x } else if y < x { b[Int(x)].island = y }
        } else if a.pointee.type == .kinematic && a.pointee.isAwake && a.pointee.sleepTime == 0 {
            c.pointee.sleepTime = 0 // Riding on something that moves.
        } else if c.pointee.type == .kinematic && c.pointee.isAwake && c.pointee.sleepTime == 0 {
            a.pointee.sleepTime = 0
        }
    }

    /// Follows parents to the root, halving the path on the way so that later searches are short.
    @inline(__always)
    private static func root(_ start: Int32, _ b: UnsafeMutablePointer<Body>) -> Int32 {
        var i = start
        while b[Int(i)].island != i {
            let grandparent = b[Int(b[Int(i)].island)].island
            b[Int(i)].island = grandparent
            i = grandparent
        }
        return i
    }
}
