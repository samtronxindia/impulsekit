/// Turns a world's state into bytes, or bytes back into state.
///
/// Every struct that is saved lists its fields once, in `save(_:)`. That one list both writes and
/// reads, so the two cannot disagree: when writing, `value` copies the field to the end of the
/// bytes; when reading, it overwrites the field with the next bytes.
///
/// Numbers are stored as they are in memory, little-endian, so a restored world has the same bits.
final class SaveCoder {
    let isReading: Bool
    /// Reading ran out of bytes or met a value that cannot be. What was read since means nothing.
    private(set) var failed = false
    /// How many fields the current struct has listed. The tests compare it with the fields it has.
    private(set) var fields = 0
    private var base: UnsafeMutableRawPointer
    private var capacity: Int
    private var count = 0
    private var at = 0

    /// Writes.
    init() {
        isReading = false
        capacity = 1 << 14
        base = .allocate(byteCount: capacity, alignment: 16)
    }
    init(reading bytes: [UInt8]) {
        isReading = true
        capacity = max(bytes.count, 1)
        count = bytes.count
        base = .allocate(byteCount: capacity, alignment: 16)
        bytes.withUnsafeBytes { if let from = $0.baseAddress { base.copyMemory(from: from, byteCount: bytes.count) } }
    }
    deinit { base.deallocate() }

    var bytes: [UInt8] { [UInt8](UnsafeRawBufferPointer(start: base, count: count)) }
    /// Everything was read, and nothing was wrong with it.
    var isDone: Bool { !failed && at == count }

    func fail() { failed = true }

    // MARK: Single values

    func value(_ x: inout Float) { raw(&x) }
    func value(_ x: inout Vec2) { raw(&x) }
    func value(_ x: inout SIMD8<Float>) { raw(&x) }
    func value(_ x: inout Int32) { raw(&x) }
    func value(_ x: inout UInt16) { raw(&x) }
    func value(_ x: inout UInt32) { raw(&x) }
    func value(_ x: inout UInt64) { raw(&x) }
    func value(_ x: inout Int) {
        var wide = Int64(x)
        raw(&wide)
        if let narrow = Int(exactly: wide) { x = narrow } else { failed = true }
    }
    /// Not copied as it is: a byte other than 0 or 1 is not a `Bool`.
    func value(_ x: inout Bool) {
        var byte: UInt8 = x ? 1 : 0
        raw(&byte)
        x = byte != 0
    }
    func value<E: RawRepresentable>(_ x: inout E) where E.RawValue == UInt8 {
        var byte = x.rawValue
        raw(&byte)
        if let known = E(rawValue: byte) { x = known } else { failed = true }
    }
    func value(_ x: inout Rot) { one { raw(&x.c); raw(&x.s) } }
    func value(_ x: inout AABB) { one { raw(&x.lower); raw(&x.upper) } }
    func value(_ x: inout Vec2?) {
        one {
            var isThere = x != nil, v = x ?? .zero
            value(&isThere); raw(&v)
            x = isThere ? v : nil
        }
    }
    func value<T: Saved>(_ x: inout T) { one { x.save(self) } }

    // MARK: Lists

    /// `blank` fills the slots before they are read.
    func list<T: Saved>(_ buffer: Buffer<T>, blank: T) {
        one {
            guard let n = size(buffer.count) else { return }
            if isReading { buffer.removeAll(); buffer.resize(n, fill: blank) }
            for i in 0..<n where !failed { buffer[i].save(self) }
        }
    }
    func list<T: Saved>(_ array: inout [T], blank: T) {
        one {
            guard let n = size(array.count) else { return }
            if isReading { array = Array(repeating: blank, count: n) }
            for i in 0..<n where !failed { array[i].save(self) }
        }
    }
    /// Plain numbers, copied in one go. `T` must have no padding and accept any bits.
    func numbers<T>(_ buffer: Buffer<T>, blank: T) {
        one {
            guard let n = size(buffer.count) else { return }
            let length = n * MemoryLayout<T>.stride
            if isReading {
                guard length <= count - at else { failed = true; return }
                buffer.removeAll(); buffer.resize(n, fill: blank)
                UnsafeMutableRawPointer(buffer.ptr).copyMemory(from: base + at, byteCount: length)
                at += length
            } else {
                reserve(length)
                (base + count).copyMemory(from: buffer.ptr, byteCount: length)
                count += length
            }
        }
    }

    /// A list's length. Each entry takes at least a byte, which bounds what a damaged length can ask for.
    private func size(_ n: Int) -> Int? {
        var n = n
        value(&n)
        if failed || isReading && (n < 0 || n > count - at) { failed = true; return nil }
        return n
    }

    // MARK: Bytes

    /// Counts what `body` lists as one field of the struct around it.
    @inline(__always) private func one(_ body: () -> Void) {
        let before = fields
        body()
        fields = before + 1
    }

    @inline(__always) private func raw<T>(_ x: inout T) {
        let n = MemoryLayout<T>.size
        fields += 1
        if isReading {
            guard n <= count - at else { failed = true; return }
            x = (base + at).loadUnaligned(as: T.self)
            at += n
        } else {
            reserve(n)
            withUnsafeBytes(of: &x) { (base + count).copyMemory(from: $0.baseAddress!, byteCount: n) }
            count += n
        }
    }

    @inline(__always) private func reserve(_ n: Int) {
        if count + n > capacity { grow(n) }
    }
    private func grow(_ n: Int) {
        capacity = max(count + n, 2 * capacity)
        let new = UnsafeMutableRawPointer.allocate(byteCount: capacity, alignment: 16)
        new.copyMemory(from: base, byteCount: count)
        base.deallocate()
        base = new
    }
}

/// Part of a world's state.
protocol Saved {
    /// Lists every stored property, in any fixed order. Changing a list changes the format: raise
    /// `WorldSnapshot.format` with it.
    mutating func save(_ c: SaveCoder)
}
