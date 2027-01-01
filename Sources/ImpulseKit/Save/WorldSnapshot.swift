/// Everything about a `World` at one moment: a save file, an undo step, a frame to rewind to.
///
/// ```swift
/// let before = world.snapshot()
/// world.step(1 / 60)
/// world.restore(before)          // as if that step had never happened
/// ```
///
/// To keep one on disk, write its `bytes` to a file, and make a snapshot from them again later:
///
/// ```swift
/// try Data(world.snapshot().bytes).write(to: url)
/// if let saved = WorldSnapshot(bytes: try Data(contentsOf: url)) { world.restore(saved) }
/// ```
public struct WorldSnapshot: Sendable, Equatable {
    /// Goes up whenever the engine's saved state changes its layout.
    static let format: UInt32 = 1
    private static let magic: [UInt8] = Array("IKWS".utf8)
    private static let headerSize = 16

    /// Without the header.
    let state: [UInt8]

    init(state: [UInt8]) { self.state = state }

    /// For a file. They start with the format's number and a checksum.
    public var bytes: [UInt8] {
        var all = Self.magic
        all.reserveCapacity(Self.headerSize + state.count)
        withUnsafeBytes(of: Self.format.littleEndian) { all.append(contentsOf: $0) }
        withUnsafeBytes(of: Self.checksum(state).littleEndian) { all.append(contentsOf: $0) }
        return all + state
    }

    /// Reads what `bytes` gave. `Data` will do as well.
    ///
    /// Nil when this is not a snapshot, when it is damaged, or when a version of the engine with
    /// another format wrote it. Have something to fall back on, such as the start of the level.
    ///
    /// The checksum finds accidents, not malice. Open only files that your own app wrote.
    public init?<Bytes: Collection>(bytes: Bytes) where Bytes.Element == UInt8 {
        let all = [UInt8](bytes), h = Self.headerSize
        guard all.count > h, Array(all[0..<4]) == Self.magic else { return nil }
        let format = all.withUnsafeBytes { UInt32(littleEndian: $0.loadUnaligned(fromByteOffset: 4, as: UInt32.self)) }
        let sum = all.withUnsafeBytes { UInt64(littleEndian: $0.loadUnaligned(fromByteOffset: 8, as: UInt64.self)) }
        let state = [UInt8](all[h...])
        guard format == Self.format, sum == Self.checksum(state) else { return nil }
        // Once through a world that nobody uses, so that `restore` cannot fail halfway.
        guard World().load(state) else { return nil }
        self.state = state
    }

    /// FNV-1a.
    private static func checksum(_ bytes: [UInt8]) -> UInt64 {
        var hash: UInt64 = 0xcbf2_9ce4_8422_2325
        for b in bytes { hash = (hash ^ UInt64(b)) &* 0x100_0000_01b3 }
        return hash
    }
}

extension World {
    /// Copies the whole state of the world: bodies, shapes, joints, contacts, the liquid, flight,
    /// the settings, and the events of the last step.
    ///
    /// It keeps the solver's memory too, so a restored world goes on exactly as this one does.
    /// Not copied are `stats`, which describe a step and not the world, and `multithreaded`, which
    /// belongs to the device.
    public func snapshot() -> WorldSnapshot {
        let coder = SaveCoder()
        save(coder)
        return WorldSnapshot(state: coder.bytes)
    }

    /// Puts the world back to the moment of a snapshot. It may come from this world or another one.
    ///
    /// Ids from before the snapshot work again, also those of things removed since. Forget the ids
    /// of things added *after* it: something new may get the same id.
    public func restore(_ snapshot: WorldSnapshot) {
        let isWhole = load(snapshot.state)
        assert(isWhole, "A snapshot is checked when it is made")
    }

    func load(_ state: [UInt8]) -> Bool {
        let coder = SaveCoder(reading: state)
        save(coder)
        return coder.isDone
    }

    private func save(_ c: SaveCoder) {
        // The settings and flight first. Changing some of them wakes all bodies, which must happen
        // to the bodies that are about to be replaced.
        saveSettings(c)
        flight.save(c)

        c.list(bodies, blank: Body()); c.list(shapes, blank: Shape()); c.list(joints, blank: Joint())
        c.value(&freeJoint); c.value(&jointCount)
        c.numbers(awakeBodies, blank: 0); c.numbers(freeBodies, blank: 0); c.numbers(freeShapes, blank: 0)
        broadPhase.save(c)
        contacts.save(c)
        c.list(&contactEvents, blank: .blank); c.list(&pendingEvents, blank: .blank); c.list(&brokenJoints, blank: .none)
        fluid.save(c)
    }

    private func saveSettings(_ c: SaveCoder) {
        var g = gravity, woken = wakeGravity, sleep = allowSleep
        c.value(&g); c.value(&woken); c.value(&sleep)
        if c.isReading { gravity = g; wakeGravity = woken; allowSleep = sleep }
        c.value(&substeps); c.value(&warmStarting); c.value(&continuousCollision)
        c.value(&restitutionThreshold); c.value(&hitSpeedThreshold)
    }
}
