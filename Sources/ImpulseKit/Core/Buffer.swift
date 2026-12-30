/// A growable array of plain-data values at a raw pointer: no reference counting,
/// no copy-on-write and no exclusivity checks in the hot loops.
///
/// `T` must be trivial (no class references, arrays or strings). Growing moves the storage,
/// so never hold `ptr` or `&buf[i]` across an `append`.
final class Buffer<T> {
    private(set) var ptr: UnsafeMutablePointer<T>
    private(set) var count = 0
    private(set) var capacity: Int

    init(capacity: Int = 16) {
        self.capacity = max(capacity, 4)
        ptr = .allocate(capacity: self.capacity)
    }
    deinit { ptr.deallocate() }

    @inline(__always) subscript(i: Int) -> T {
        unsafeAddress { assert(i >= 0 && i < count); return UnsafePointer(ptr + i) }
        unsafeMutableAddress { assert(i >= 0 && i < count); return ptr + i }
    }
    @inline(__always) subscript(i: Int32) -> T {
        unsafeAddress { assert(i >= 0 && i < count); return UnsafePointer(ptr + Int(i)) }
        unsafeMutableAddress { assert(i >= 0 && i < count); return ptr + Int(i) }
    }
    func reserve(_ n: Int) {
        guard n > capacity else { return }
        let cap = max(n, capacity * 2)
        let p = UnsafeMutablePointer<T>.allocate(capacity: cap)
        p.update(from: ptr, count: count)
        ptr.deallocate()
        ptr = p
        capacity = cap
    }
    @inline(__always) func append(_ v: T) {
        if count == capacity { reserve(count + 1) }
        (ptr + count).initialize(to: v)
        count += 1
    }
    @inline(__always) func removeLast() { count -= 1 }
    /// Moves the last element into slot `i`.
    @inline(__always) func swapRemove(_ i: Int) { count -= 1; if i != count { ptr[i] = ptr[count] } }
    @inline(__always) func removeAll() { count = 0 }
    /// Sets the count, filling any new slots with `v`.
    func resize(_ n: Int, fill v: T) {
        reserve(n)
        if n > count { (ptr + count).initialize(repeating: v, count: n - count) }
        count = n
    }
}
