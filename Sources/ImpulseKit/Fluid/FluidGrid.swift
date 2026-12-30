/// A grid of square cells as wide as the smoothing kernel, so that all neighbors of a particle are in
/// its own cell and the eight around it.
///
/// The world has no edges, but the table has: it wraps around, like a sheet rolled into a torus. Two
/// far-apart cells may then share a slot, which costs a few wasted distance checks and nothing else.
struct FluidGrid {
    private(set) var log2Width: Int32 = 3
    private(set) var maskX: Int32 = 7
    private(set) var maskY: Int32 = 7
    private(set) var invCell: Float = 1
    /// Particles of cell c are `cellStart[c]..<cellStart[c + 1]` after sorting. Cells run along x, so a
    /// row of cells is one run of memory.
    let cellStart = Buffer<Int32>()
    /// Where each particle goes.
    let target = Buffer<Int32>()
    private let cellOfParticle = Buffer<Int32>()

    var width: Int32 { maskX + 1 }
    var cellCount: Int { Int(maskX + 1) * Int(maskY + 1) }

    /// Chooses a table that covers the bounds without wrapping, if that is affordable.
    mutating func fit(_ bounds: AABB, cell: Float) {
        func log2Size(_ extent: Float, _ most: Int32) -> Int32 {
            var l: Int32 = 3
            while l < most && Float(1 << l) < extent / cell + 3 { l += 1 }
            return l
        }
        let size = bounds.upper - bounds.lower
        log2Width = log2Size(size.x, 9)
        maskX = 1 << log2Width - 1
        maskY = 1 << log2Size(size.y, 8) - 1
        invCell = 1 / cell
        cellStart.resize(cellCount + 1, fill: 0)
    }

    /// Rounds down, and keeps far-off values within what an Int32 holds.
    @inline(__always) static func floor(_ x: Float) -> Int32 { Int32(max(-1e9, min(1e9, x)).rounded(.down)) }

    /// Unwrapped cell coordinates.
    @inline(__always) func cell(_ p: Vec2) -> SIMD2<Int32> {
        SIMD2(FluidGrid.floor(p.x * invCell), FluidGrid.floor(p.y * invCell))
    }
    @inline(__always) func slot(_ x: Int32, _ y: Int32) -> Int32 { (y & maskY) << log2Width | (x & maskX) }

    /// Counting sort: count per cell, sum up to get each cell's start, then hand out places in order.
    func sort(_ pos: UnsafePointer<Vec2>, _ n: Int) {
        cellOfParticle.resize(n, fill: 0); target.resize(n, fill: 0)
        let of = cellOfParticle.ptr, start = cellStart.ptr, to = target.ptr
        start.update(repeating: 0, count: cellCount + 1)
        for i in 0..<n {
            let c = cell(pos[i]), s = slot(c.x, c.y)
            of[i] = s
            start[Int(s)] += 1
        }
        var sum: Int32 = 0
        for c in 0...cellCount { let k = start[c]; start[c] = sum; sum += k }
        for i in 0..<n { let c = Int(of[i]); to[i] = start[c]; start[c] += 1 }
        // Handing out places moved every start to its cell's end. Shift them back.
        var previous: Int32 = 0
        for c in 0..<cellCount { let end = start[c]; start[c] = previous; previous = end }
    }
}
