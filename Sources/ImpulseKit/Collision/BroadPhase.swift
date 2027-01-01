/// Finds shapes whose padded boxes overlap, using a dynamic bounding-box tree.
///
/// Every leaf is one shape's box, padded so that small motions leave the tree alone; every inner
/// node's box holds its two children. Insertion and rotations both follow the surface area
/// heuristic: the smaller the boxes' total perimeter, the fewer nodes a query visits. Where that
/// alone would let one side grow deep, rotations restore balance, so the height stays logarithmic.
///
/// Queries do not change the tree, so they may be nested or run on several threads.
final class BroadPhase {
    struct Node {
        var box: AABB
        /// Next free node, for nodes not in use.
        var parent = K.nullIndex
        var child1 = K.nullIndex
        var child2 = K.nullIndex
        /// 0 for leaves.
        var height: Int32 = 0
        var shape = K.nullIndex
        /// Place in the move buffer, or null.
        var moveSlot = K.nullIndex
        @inline(__always) var isLeaf: Bool { child1 == K.nullIndex }
    }

    private let nodes = Buffer<Node>(capacity: 256)
    private var root = K.nullIndex
    private var freeList = K.nullIndex
    /// Proxies created or moved since the last `updatePairs`. Destroyed ones leave a null behind.
    private let moved = Buffer<Int32>(capacity: 128)

    // MARK: Proxies

    /// `shape` is the index handed back by queries. Boxes are stored padded by `margin`.
    func createProxy(_ box: AABB, margin: Float, shape: Int32) -> Int32 {
        let leaf = allocateNode()
        nodes[leaf].box = box.isFinite ? box.expanded(by: margin) : AABB(lower: .zero, upper: .zero)
        nodes[leaf].shape = shape
        insertLeaf(leaf)
        markMoved(leaf)
        return leaf
    }

    func destroyProxy(_ proxy: Int32) {
        guard isProxy(proxy) else { return }
        let slot = nodes[proxy].moveSlot
        if slot != K.nullIndex { moved[slot] = K.nullIndex }
        removeLeaf(proxy)
        freeNode(proxy)
    }

    /// Call with the shape's new tight box. Returns true when it left its padded box and the tree changed.
    @discardableResult func moveProxy(_ proxy: Int32, to box: AABB, margin: Float) -> Bool {
        // A box that is not finite would poison every box above it.
        guard isProxy(proxy), box.isFinite else { return false }
        let padded = nodes[proxy].box
        // A box that shrank a lot, such as a turning plank's, is stored anew to avoid false pairs.
        if padded.contains(box) && box.expanded(by: 4 * margin).contains(padded) { return false }
        removeLeaf(proxy)
        nodes[proxy].box = box.expanded(by: margin)
        insertLeaf(proxy)
        markMoved(proxy)
        return true
    }

    private func isProxy(_ i: Int32) -> Bool { i >= 0 && i < nodes.count && nodes[i].shape != K.nullIndex }

    private func markMoved(_ proxy: Int32) {
        guard nodes[proxy].moveSlot == K.nullIndex else { return }
        nodes[proxy].moveSlot = Int32(moved.count)
        moved.append(proxy)
    }

    // MARK: Queries

    /// Reports overlapping pairs in which at least one proxy was created or moved since the last call.
    /// Each pair once, lower shape index first, in an order that does not depend on addresses or hashing.
    /// The callback may create contacts but must not touch the tree.
    func updatePairs(_ body: (_ shapeA: Int32, _ shapeB: Int32) -> Void) {
        let nodes = nodes.ptr
        withStack { stack in
            for i in 0..<moved.count {
                let proxy = moved[i]
                guard proxy != K.nullIndex else { continue }
                let shape = nodes[Int(proxy)].shape
                visit(nodes[Int(proxy)].box, stack) { other in
                    // When both moved, both searches find the pair; the lower proxy reports it.
                    let n = nodes + Int(other)
                    if n.pointee.moveSlot != K.nullIndex && other <= proxy { return true }
                    if shape < n.pointee.shape { body(shape, n.pointee.shape) } else { body(n.pointee.shape, shape) }
                    return true
                }
            }
        }
        for i in 0..<moved.count where moved[i] != K.nullIndex { nodes[Int(moved[i])].moveSlot = K.nullIndex }
        moved.removeAll()
    }

    /// Return false from `body` to stop.
    func query(_ box: AABB, _ body: (_ shape: Int32) -> Bool) {
        let nodes = nodes.ptr
        withStack { visit(box, $0) { body(nodes[Int($0)].shape) } }
    }

    /// `body` returns the new maximum fraction: the hit fraction to clip the ray, the old maximum to go on, 0 to stop.
    func rayCast(from a: Vec2, to b: Vec2, _ body: (_ shape: Int32, _ maxFraction: Float) -> Float) {
        guard root != K.nullIndex else { return }
        let nodes = nodes.ptr
        // Separating axes of a segment and a box: x and y, through the segment's own box, and the segment's normal.
        let normal = (b - a).leftPerp, absNormal = Vec2(abs(normal.x), abs(normal.y))
        var maxFraction: Float = 1
        var ray = AABB(lower: pointwiseMin(a, b), upper: pointwiseMax(a, b))
        withStack { stack in
            var top = 1
            stack[0] = root
            while top > 0 {
                top -= 1
                let n = nodes + Int(stack[top]), box = n.pointee.box
                guard box.overlaps(ray), abs(normal.dot(a - box.center)) <= absNormal.dot(box.extents) else { continue }
                if n.pointee.isLeaf {
                    let f = body(n.pointee.shape, maxFraction)
                    if f <= 0 { return }
                    if f < maxFraction {
                        maxFraction = f
                        let end = a + f * (b - a)
                        ray = AABB(lower: pointwiseMin(a, end), upper: pointwiseMax(a, end))
                    }
                } else {
                    // Nearer child first, so that an early hit cuts off the rest.
                    let c1 = n.pointee.child1, c2 = n.pointee.child2
                    let firstIsNearer = (nodes[Int(c1)].box.center - nodes[Int(c2)].box.center).dot(b - a) < 0
                    stack[top] = firstIsNearer ? c2 : c1
                    stack[top + 1] = firstIsNearer ? c1 : c2
                    top += 2
                }
            }
        }
    }

    /// Tree boxes with their depth, for drawing.
    func forEachNode(_ body: (_ box: AABB, _ depth: Int, _ isLeaf: Bool) -> Void) {
        guard root != K.nullIndex else { return }
        var stack = [(root, 0)]
        while let (i, depth) = stack.popLast() {
            let n = nodes[i]
            body(n.box, depth, n.isLeaf)
            if !n.isLeaf { stack.append((n.child2, depth + 1)); stack.append((n.child1, depth + 1)) }
        }
    }

    var height: Int { root == K.nullIndex ? 0 : Int(nodes[root].height) }

    /// Room for a depth-first walk: one waiting sibling per level, plus the last pair. On the call
    /// stack, unlike a shared buffer, so walks can nest.
    @inline(__always) private func withStack(_ body: (UnsafeMutablePointer<Int32>) -> Void) {
        withUnsafeTemporaryAllocation(of: Int32.self, capacity: height + 2) { body($0.baseAddress!) }
    }

    /// Calls `body` with every leaf that overlaps `box`, until it returns false.
    @inline(__always) private func visit(_ box: AABB, _ stack: UnsafeMutablePointer<Int32>, _ body: (Int32) -> Bool) {
        guard root != K.nullIndex else { return }
        let nodes = nodes.ptr
        var top = 1
        stack[0] = root
        while top > 0 {
            top -= 1
            let i = stack[top], n = nodes + Int(i)
            guard n.pointee.box.overlaps(box) else { continue }
            if n.pointee.isLeaf {
                if !body(i) { return }
            } else {
                stack[top] = n.pointee.child2
                stack[top + 1] = n.pointee.child1
                top += 2
            }
        }
    }

    // MARK: Tree

    private func allocateNode() -> Int32 {
        let fresh = Node(box: AABB(lower: .zero, upper: .zero))
        if freeList == K.nullIndex {
            nodes.append(fresh)
            return Int32(nodes.count - 1)
        }
        let i = freeList
        freeList = nodes[i].parent
        nodes[i] = fresh
        return i
    }

    private func freeNode(_ i: Int32) {
        nodes[i].shape = K.nullIndex
        nodes[i].parent = freeList
        freeList = i
    }

    private func insertLeaf(_ leaf: Int32) {
        guard root != K.nullIndex else {
            root = leaf
            nodes[leaf].parent = K.nullIndex
            return
        }
        let sibling = bestSibling(for: nodes[leaf].box)
        let parent = allocateNode(), grandparent = nodes[sibling].parent
        nodes[parent].parent = grandparent
        nodes[parent].child1 = sibling
        nodes[parent].child2 = leaf
        nodes[sibling].parent = parent
        nodes[leaf].parent = parent
        replaceChild(of: grandparent, sibling, with: parent)
        refit(from: parent)
    }

    private func removeLeaf(_ leaf: Int32) {
        guard leaf != root else { root = K.nullIndex; return }
        let parent = nodes[leaf].parent, grandparent = nodes[parent].parent
        let sibling = nodes[parent].child1 == leaf ? nodes[parent].child2 : nodes[parent].child1
        nodes[sibling].parent = grandparent
        replaceChild(of: grandparent, parent, with: sibling)
        freeNode(parent)
        refit(from: grandparent)
    }

    private func replaceChild(of parent: Int32, _ old: Int32, with new: Int32) {
        if parent == K.nullIndex { root = new }
        else if nodes[parent].child1 == old { nodes[parent].child1 = new }
        else { nodes[parent].child2 = new }
    }

    /// Walks down from the root towards the child whose box would grow least, and stops where pairing up is cheapest.
    private func bestSibling(for box: AABB) -> Int32 {
        let nodes = nodes.ptr
        var i = root
        while !nodes[Int(i)].isLeaf {
            let n = nodes[Int(i)]
            let combined = n.box.union(box).perimeter
            // Pairing up here adds a node of this size; going down grows this one instead.
            let costHere = 2 * combined, growth = 2 * (combined - n.box.perimeter)
            @inline(__always) func costBelow(_ c: Int32) -> Float {
                let child = nodes + Int(c), p = child.pointee.box.union(box).perimeter
                return growth + (child.pointee.isLeaf ? 2 * p : p - child.pointee.box.perimeter)
            }
            let cost1 = costBelow(n.child1), cost2 = costBelow(n.child2)
            if costHere < cost1 && costHere < cost2 { break }
            // Equal costs, as with many identical boxes, go to the shallower side to keep the tree balanced.
            let toFirst = cost1 != cost2 ? cost1 < cost2 : nodes[Int(n.child1)].height <= nodes[Int(n.child2)].height
            i = toFirst ? n.child1 : n.child2
        }
        return i
    }

    /// Restores boxes and heights from `start` up to the root, improving the tree on the way.
    private func refit(from start: Int32) {
        let nodes = nodes.ptr
        var i = start
        while i != K.nullIndex {
            let n = nodes + Int(i)
            rotate(n, i)
            let a = nodes + Int(n.pointee.child1), b = nodes + Int(n.pointee.child2)
            n.pointee.box = a.pointee.box.union(b.pointee.box)
            n.pointee.height = 1 + max(a.pointee.height, b.pointee.height)
            i = n.pointee.parent
        }
    }

    /// How much deeper one side may be than the other.
    private static let maxImbalance: Int32 = 4

    /// Tree rotation: swaps a child with a grandchild on the other side when that shrinks the
    /// other child's box most, or when the other side is too deep. The node's own box stays the same.
    @inline(__always) private func rotate(_ n: UnsafeMutablePointer<Node>, _ index: Int32) {
        let nodes = nodes.ptr
        var bestGain: Float = 0
        var up = K.nullIndex, down = K.nullIndex, middle = K.nullIndex
        @inline(__always) func consider(_ child: Int32, _ other: Int32) {
            let o = nodes[Int(other)]
            guard !o.isLeaf else { return }
            let box = nodes[Int(child)].box, before = o.box.perimeter
            let gain1 = before - nodes[Int(o.child2)].box.union(box).perimeter
            let gain2 = before - nodes[Int(o.child1)].box.union(box).perimeter
            if gain1 > bestGain { bestGain = gain1; up = o.child1; down = child; middle = other }
            if gain2 > bestGain { bestGain = gain2; up = o.child2; down = child; middle = other }
        }
        let c1 = n.pointee.child1, c2 = n.pointee.child2
        let deeper = nodes[Int(c1)].height - nodes[Int(c2)].height
        if abs(deeper) > Self.maxImbalance {
            (down, middle) = deeper > 0 ? (c2, c1) : (c1, c2)
            let m = nodes[Int(middle)]
            up = nodes[Int(m.child1)].height > nodes[Int(m.child2)].height ? m.child1 : m.child2
        } else {
            consider(c1, c2)
            consider(c2, c1)
        }
        guard up != K.nullIndex else { return }

        let m = nodes + Int(middle)
        if n.pointee.child1 == down { n.pointee.child1 = up } else { n.pointee.child2 = up }
        if m.pointee.child1 == up { m.pointee.child1 = down } else { m.pointee.child2 = down }
        nodes[Int(up)].parent = index
        nodes[Int(down)].parent = middle
        let a = nodes + Int(m.pointee.child1), b = nodes + Int(m.pointee.child2)
        m.pointee.box = a.pointee.box.union(b.pointee.box)
        m.pointee.height = 1 + max(a.pointee.height, b.pointee.height)
    }

    /// Checks links, boxes, heights and the free list. For tests.
    func isConsistent() -> Bool {
        var used = 0
        func check(_ i: Int32, parent: Int32) -> Bool {
            used += 1
            let n = nodes[i]
            guard n.parent == parent else { return false }
            if n.isLeaf { return n.height == 0 && n.shape != K.nullIndex }
            let a = nodes[n.child1], b = nodes[n.child2]
            return n.height == 1 + max(a.height, b.height) && n.box == a.box.union(b.box)
                && check(n.child1, parent: i) && check(n.child2, parent: i)
        }
        if root != K.nullIndex && !check(root, parent: K.nullIndex) { return false }
        var free = freeList
        while free != K.nullIndex { used += 1; free = nodes[free].parent }
        return used == nodes.count
    }
}

extension AABB {
    @inline(__always) fileprivate var isFinite: Bool {
        // Any infinity or NaN makes this sum infinite or NaN.
        (lower.x + lower.y + upper.x + upper.y).isFinite
    }
}

extension BroadPhase.Node: Saved {
    mutating func save(_ c: SaveCoder) {
        c.value(&box); c.value(&parent); c.value(&child1); c.value(&child2)
        c.value(&height); c.value(&shape); c.value(&moveSlot)
    }
}

extension BroadPhase {
    /// The tree as it stands. A new one over the same boxes would answer queries in another order.
    func save(_ c: SaveCoder) {
        c.list(nodes, blank: Node(box: AABB(lower: .zero, upper: .zero)))
        c.value(&root); c.value(&freeList)
        c.numbers(moved, blank: 0)
    }
}
