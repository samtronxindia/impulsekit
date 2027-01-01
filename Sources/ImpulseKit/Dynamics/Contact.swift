/// Two shapes whose padded boxes overlap, touching or not. Trivial; lives in `ContactStore`.
struct Contact {
    /// `shapeA < shapeB`, always.
    var shapeA: Int32 = K.nullIndex
    var shapeB: Int32 = K.nullIndex
    var bodyA: Int32 = K.nullIndex
    var bodyB: Int32 = K.nullIndex
    /// Doubly linked list through all contacts of each body. Link: contact << 1 | side.
    var nextA: Int32 = K.nullIndex
    var prevA: Int32 = K.nullIndex
    var nextB: Int32 = K.nullIndex
    var prevB: Int32 = K.nullIndex
    /// Position in `ContactStore.awake`, or null while both bodies rest.
    var awakeSlot: Int32 = K.nullIndex
    var friction: Float = 0
    var restitution: Float = 0
    var isSensor = false
    /// The shapes really touch, rather than being within the speculative distance. Drives events.
    var isTouching = false
    var manifold = Manifold()
}

/// All contacts, plus the compact list of those worth looking at in a step.
///
/// Slots are recycled last-in first-out, so the same calls always give the same layout.
final class ContactStore {
    let all = Buffer<Contact>(capacity: 256)
    /// Contacts with at least one awake body. Everything a step does loops over this, which is
    /// why sleeping piles are free.
    let awake = Buffer<Int32>(capacity: 256)
    private let free = Buffer<Int32>()
    private var pairs = PairSet()

    var count: Int { all.count - free.count }

    func contains(_ shapeA: Int32, _ shapeB: Int32) -> Bool { pairs.contains(PairSet.key(shapeA, shapeB)) }

    func create(_ contact: Contact, _ bodies: UnsafeMutablePointer<Body>) -> Int32 {
        pairs.insert(PairSet.key(contact.shapeA, contact.shapeB))
        let index: Int32
        if free.count > 0 {
            index = free[free.count - 1]; free.removeLast()
            all[index] = contact
        } else {
            index = Int32(all.count)
            all.append(contact)
        }
        link(index, side: 0, bodies)
        link(index, side: 1, bodies)
        return index
    }

    func destroy(_ index: Int32, _ bodies: UnsafeMutablePointer<Body>) {
        setAwake(index, false)
        let c = all[index]
        pairs.remove(PairSet.key(c.shapeA, c.shapeB))
        unlink(body: c.bodyA, next: c.nextA, prev: c.prevA, bodies)
        unlink(body: c.bodyB, next: all[index].nextB, prev: all[index].prevB, bodies)
        all[index].shapeA = K.nullIndex
        free.append(index)
    }

    /// Moves a contact in or out of the awake list in constant time.
    func setAwake(_ index: Int32, _ on: Bool) {
        let slot = all[index].awakeSlot
        if on && slot == K.nullIndex {
            all[index].awakeSlot = Int32(awake.count)
            awake.append(index)
        } else if !on && slot != K.nullIndex {
            all[index].awakeSlot = K.nullIndex
            awake.swapRemove(Int(slot))
            if Int(slot) < awake.count { all[awake[slot]].awakeSlot = slot }
        }
    }

    /// Drops contacts between resting bodies from the awake list, keeping the order of the others.
    func removeResting(_ bodies: UnsafeMutablePointer<Body>) {
        var kept = 0
        for i in 0..<awake.count {
            let index = awake[i]
            if bodies[Int(all[index].bodyA)].isSimulated || bodies[Int(all[index].bodyB)].isSimulated {
                awake[kept] = index
                all[index].awakeSlot = Int32(kept)
                kept += 1
            } else {
                all[index].awakeSlot = K.nullIndex
            }
        }
        while awake.count > kept { awake.removeLast() }
    }

    /// The link after `link` in the same body's list.
    @inline(__always) func next(_ link: Int32) -> Int32 {
        link & 1 == 0 ? all[link >> 1].nextA : all[link >> 1].nextB
    }

    private func link(_ index: Int32, side: Int32, _ bodies: UnsafeMutablePointer<Body>) {
        let body = Int(side == 0 ? all[index].bodyA : all[index].bodyB)
        let head = bodies[body].contactHead, link = index << 1 | side
        if side == 0 { all[index].nextA = head; all[index].prevA = K.nullIndex }
        else { all[index].nextB = head; all[index].prevB = K.nullIndex }
        if head != K.nullIndex { setPrev(of: head, link) }
        bodies[body].contactHead = link
    }
    private func unlink(body: Int32, next: Int32, prev: Int32, _ bodies: UnsafeMutablePointer<Body>) {
        if next != K.nullIndex { setPrev(of: next, prev) }
        if prev == K.nullIndex { bodies[Int(body)].contactHead = next }
        else if prev & 1 == 0 { all[prev >> 1].nextA = next }
        else { all[prev >> 1].nextB = next }
    }
    private func setPrev(of link: Int32, _ prev: Int32) {
        if link & 1 == 0 { all[link >> 1].prevA = prev } else { all[link >> 1].prevB = prev }
    }
}

/// A set of shape pairs: an open-addressing hash table with linear probing.
///
/// Answers "do these two already have a contact?" without walking lists. Deleting shifts later
/// entries back instead of leaving tombstones, so lookups stay short however long a game runs.
final class PairSet {
    private var slots: UnsafeMutablePointer<UInt64>
    private var mask: Int
    private(set) var count = 0

    init() {
        mask = 255
        slots = .allocate(capacity: 256)
        slots.initialize(repeating: 0, count: 256)
    }
    deinit { slots.deallocate() }

    /// Never 0, which marks an empty slot, because `a < b`.
    @inline(__always) static func key(_ a: Int32, _ b: Int32) -> UInt64 {
        UInt64(UInt32(bitPattern: a)) << 32 | UInt64(UInt32(bitPattern: b))
    }
    /// Fibonacci hashing: the high bits of a multiplication by 2⁶⁴/φ are well mixed.
    @inline(__always) private func home(_ key: UInt64) -> Int {
        Int(truncatingIfNeeded: (key &* 0x9E37_79B9_7F4A_7C15) >> 40) & mask
    }
    @inline(__always) private func find(_ key: UInt64) -> Int {
        var i = home(key)
        while slots[i] != 0 && slots[i] != key { i = (i + 1) & mask }
        return i
    }
    func contains(_ key: UInt64) -> Bool { slots[find(key)] == key }
    func insert(_ key: UInt64) {
        if 2 * (count + 1) > mask { grow() }
        let i = find(key)
        if slots[i] == 0 { slots[i] = key; count += 1 }
    }
    func remove(_ key: UInt64) {
        var hole = find(key)
        guard slots[hole] == key else { return }
        count -= 1
        var i = hole
        while true {
            i = (i + 1) & mask
            if slots[i] == 0 { break }
            // An entry may fill the hole unless its home lies after the hole (cyclically).
            if (i - home(slots[i])) & mask >= (i - hole) & mask { slots[hole] = slots[i]; hole = i }
        }
        slots[hole] = 0
    }
    private func grow() {
        let old = slots, n = mask + 1
        mask = 2 * n - 1
        slots = .allocate(capacity: 2 * n)
        slots.initialize(repeating: 0, count: 2 * n)
        for i in 0..<n where old[i] != 0 { slots[find(old[i])] = old[i] }
        old.deallocate()
    }
}

extension ContactStore {
    func save(_ c: SaveCoder) {
        c.list(all, blank: Contact())
        c.numbers(awake, blank: 0); c.numbers(free, blank: 0)
        guard c.isReading else { return }
        // Only ever asked whether it holds a pair, so it need not look the same inside.
        pairs = PairSet()
        for i in 0..<all.count where all[i].shapeA != K.nullIndex { pairs.insert(PairSet.key(all[i].shapeA, all[i].shapeB)) }
    }
}
