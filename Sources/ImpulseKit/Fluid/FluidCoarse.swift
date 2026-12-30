/// The coarse half of the pressure solver.
///
/// Neighbors only talk to neighbors, so an iteration carries pressure one layer of particles further. In a pool 50 layers
/// deep, the bottom would learn of a splash long after it happened, and the water would bounce like a spring until then.
/// The cure is a second, coarse level (the multigrid idea: Brandt 1977; for particles, Takahashi & Lin 2016): approximate
/// the change of pressure by a grid function P with a node every few particles, bilinear in between. That is a small linear
/// system, solved by successive over-relaxation, and it settles all the slow, long waves at once.
/// The particle iterations then only have the short ones left, which they are good at.
///
/// Derivation: with λ(j) = P(x(j)) and P nearly linear around particle k, the velocity change of k is
///     dv(k) = −Σ (P(k) + P(j)) ∇w(kj) ≈ −P(k) lean(k) − reach(k) ∇P(k)
/// so node N moves k by −W(k,N), where W = hat(N) lean + reach ∇hat(N), and the system is A = Σ Wᵀ W over all particles.
struct FluidCoarse {
    /// Per particle: Σ ∇w to all it presses on, itself included.
    let lean = Buffer<Vec2>()
    /// Per particle: ½ Σ |∇w| r.
    let reach = Buffer<Float>()
    /// Per particle: what bodies in contact add to the diagonal.
    let bodyShare = Buffer<Float>()

    /// One node: half of its symmetric row (itself, right, and three above), the right side and the solution.
    private struct Node {
        var own: Float = 0, right: Float = 0, upLeft: Float = 0, up: Float = 0, upRight: Float = 0
        var rhs: Float = 0, value: Float = 0
    }
    private let nodes = Buffer<Node>()
    /// Nodes with particles around them.
    private let active = Buffer<Int32>()
    private var log2Width: Int32 = 2, maskX: Int32 = 3, maskY: Int32 = 3, invSize: Float = 1

    @inline(__always) private func locate(_ p: Vec2) -> (x: Int32, y: Int32, f: Vec2) {
        // Halving the grid's own cell numbers keeps blocks and rows of cells in step, even for absurd positions.
        let q = p * invSize, x = FluidGrid.floor(2 * q.x) >> 1, y = FluidGrid.floor(2 * q.y) >> 1
        return (x, y, Vec2(max(0, min(1, q.x - Float(x))), max(0, min(1, q.y - Float(y)))))
    }
    @inline(__always) private func slot(_ x: Int32, _ y: Int32) -> Int { Int((y & maskY) << log2Width | (x & maskX)) }

    func resize(_ n: Int) { lean.resize(n, fill: .zero); reach.resize(n, fill: 0); bodyShare.resize(n, fill: 0) }

    /// Runs `body` over all particles in rows of blocks, even rows first, then odd ones. A block's particles write to its four
    /// corner nodes, so rows of the same parity never meet and can run in parallel.
    @inline(__always)
    private func forRows(_ grid: FluidGrid, threads: Bool, _ body: (Range<Int>) -> Void) {
        let rows = Int(maskY + 1), start = grid.cellStart.ptr, perRow = 2 * Int(grid.width)
        for parity in 0...1 {
            parallelFor(rows / 2, grain: 2, enabled: threads) { range in
                for r in range {
                    let row = 2 * r + parity
                    body(Int(start[row * perRow])..<Int(start[(row + 1) * perRow]))
                }
            }
        }
    }

    /// Builds the matrix. Positions stay put during a substep, so once is enough.
    mutating func assemble(_ pos: UnsafePointer<Vec2>, _ grid: FluidGrid, threads: Bool) {
        log2Width = grid.log2Width - 1; maskX = grid.maskX >> 1; maskY = grid.maskY >> 1
        invSize = 0.5 * grid.invCell
        let total = Int(maskX + 1) * Int(maskY + 1)
        nodes.resize(total, fill: Node())
        let nodes = nodes.ptr, lean = lean.ptr, reach = reach.ptr, bodyShare = bodyShare.ptr
        nodes.update(repeating: Node(), count: total)
        let invSize = invSize, me = self
        forRows(grid, threads: threads) { range in
            for k in range {
                let (x, y, f) = me.locate(pos[k]), g = 1 - f, r = reach[k] * invSize, l = lean[k]
                let w00 = g.x * g.y * l + r * Vec2(-g.y, -g.x), w10 = f.x * g.y * l + r * Vec2(g.y, -f.x)
                let w01 = g.x * f.y * l + r * Vec2(-f.y, g.x), w11 = f.x * f.y * l + r * Vec2(f.y, f.x)
                let n00 = nodes + me.slot(x, y), n10 = nodes + me.slot(x &+ 1, y), n01 = nodes + me.slot(x, y &+ 1), n11 = nodes + me.slot(x &+ 1, y &+ 1)
                let share = bodyShare[k]
                n00.pointee.own += w00.dot(w00) + share * g.x * g.y
                n10.pointee.own += w10.dot(w10) + share * f.x * g.y
                n01.pointee.own += w01.dot(w01) + share * g.x * f.y
                n11.pointee.own += w11.dot(w11) + share * f.x * f.y
                n00.pointee.right += w00.dot(w10)
                n01.pointee.right += w01.dot(w11)
                n00.pointee.up += w00.dot(w01)
                n10.pointee.up += w10.dot(w11)
                n00.pointee.upRight += w00.dot(w11)
                n10.pointee.upLeft += w10.dot(w01)
            }
        }
        active.removeAll()
        for n in 0..<total where nodes[n].own > 0 { active.append(Int32(n)) }
    }

    /// Solves for the pressure change that cancels `excess`, the rate at which each constraint is being violated.
    func solve(_ pos: UnsafePointer<Vec2>, excess: UnsafePointer<Float>, _ n: Int, _ grid: FluidGrid, threads: Bool) {
        let nodes = nodes.ptr, me = self
        for a in 0..<active.count { nodes[Int(active[a])].rhs = 0; nodes[Int(active[a])].value = 0 }
        forRows(grid, threads: threads) { range in
            for k in range where excess[k] != 0 {
                let (x, y, f) = me.locate(pos[k]), g = 1 - f, e = excess[k]
                nodes[me.slot(x, y)].rhs += g.x * g.y * e
                nodes[me.slot(x &+ 1, y)].rhs += f.x * g.y * e
                nodes[me.slot(x, y &+ 1)].rhs += g.x * f.y * e
                nodes[me.slot(x &+ 1, y &+ 1)].rhs += f.x * f.y * e
            }
        }
        let width = 1 << log2Width, mx = Int(maskX), last = Int(maskY) << log2Width | mx
        for sweep in 0..<Tuning.coarseSweeps {
            for a in 0..<active.count {
                // Back and forth, so that news travels both ways.
                let i = Int(active[sweep & 1 == 0 ? a : active.count - 1 - a])
                let row = i & ~mx, x = i & mx
                let left = row | ((x &- 1) & mx), right = row | ((x &+ 1) & mx)
                let above = (row &+ width) & last, below = (row &- width) & last
                let n = nodes[i]
                var sum = n.rhs
                sum -= n.right * nodes[right].value + nodes[left].right * nodes[left].value
                sum -= n.up * nodes[above | x].value + n.upLeft * nodes[above | (left & mx)].value + n.upRight * nodes[above | (right & mx)].value
                let b = nodes[below | x], bl = nodes[below | (left & mx)], br = nodes[below | (right & mx)]
                sum -= b.up * b.value + bl.upRight * bl.value + br.upLeft * br.value
                nodes[i].value += Tuning.overRelaxation * (sum / (n.own * 1.01) - n.value)
            }
        }
    }

    /// The solution at a point.
    @inline(__always) func value(at p: Vec2) -> Float {
        let (x, y, f) = locate(p), g = 1 - f, nodes = nodes.ptr
        return g.y * (g.x * nodes[slot(x, y)].value + f.x * nodes[slot(x &+ 1, y)].value)
            + f.y * (g.x * nodes[slot(x, y &+ 1)].value + f.x * nodes[slot(x &+ 1, y &+ 1)].value)
    }
}
