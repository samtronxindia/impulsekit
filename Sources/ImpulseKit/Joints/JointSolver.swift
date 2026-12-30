// How joints are solved
//
// Every constraint removes some relative velocity Cdot and corrects a position error C. Each
// solve updates an accumulated impulse λ (sequential impulses, Catto 2005) by
//
//     Δλ = -(1/K)·(velocity·Cdot + position·C) - decay·λ
//
// K is the relative velocity caused by a unit impulse. `Gains` holds the three factors. They
// make the constraint hard or soft; the solving code is the same.

/// How strongly a constraint reacts to velocity and position, and how fast its impulse fades.
/// `velocity + decay` is 1.
struct Gains {
    var velocity: Float
    var position: Float
    var decay: Float

    /// Stops all relative velocity and ignores the position error.
    static let rigid = Gains(velocity: 1, position: 0, decay: 0)

    init(velocity: Float, position: Float, decay: Float) {
        self.velocity = velocity; self.position = position; self.decay = decay
    }
    init(_ s: Softness) {
        velocity = s.massScale; position = s.massScale * s.biasRate; decay = s.impulseScale
    }

    /// A real spring and damper with the given frequency (for the two bodies' effective mass).
    ///
    /// `Softness` uses implicit Euler, which is always stable but adds damping of its own
    /// (a damping ratio of ωh/2). That is harmless when hiding errors, wrong for a spring one
    /// can see swing. Here the spring force is taken θh ahead: θ is near 0 for slow springs
    /// (symplectic Euler: no added damping) and rises to 1 (implicit Euler) for springs too fast for
    /// the substep. The static sag is exact: g/ω².
    init(springHertz hertz: Float, dampingRatio: Float, h: Float) {
        // Fewer than four substeps per swing cannot show a swing, and in a net of springs that
        // stiff the neighbors' corrections would build on each other. 60 Hz at 4 substeps.
        let omega = 2 * .pi * min(hertz, 0.25 / h)
        let hc = 2 * dampingRatio * omega * h, hhk = omega * h * omega * h
        let theta = min(1, 2 * hhk * hhk)
        decay = 1 / (1 + hc + theta * hhk)
        velocity = 1 - decay
        position = omega * omega * h * decay
    }
}

/// Called by `World.step`. Skips joints whose bodies are both asleep or fixed.
enum JointSolver {
    static func prepare(_ joints: Buffer<Joint>, _ bodies: UnsafeMutablePointer<Body>, _ ctx: StepContext) {
        let js = joints.ptr
        for i in 0..<joints.count where js[i].isAlive {
            let a = bodies[Int(js[i].bodyA)], b = bodies[Int(js[i].bodyB)]
            let movesA = a.isAwake && a.type == .dynamic && js[i].kind != .mouse
            js[i].isActive = movesA || (b.isAwake && b.type == .dynamic)
            guard js[i].isActive else { continue }
            prepare(&js[i], a, b, ctx)
        }
    }

    private static func prepare(_ j: inout Joint, _ a: Body, _ b: Body, _ ctx: StepContext) {
        // A sleeping body acts as a fixed one.
        j.invMassA = a.isSimulated ? a.invMass : 0
        j.invInertiaA = a.isSimulated ? a.invInertia : 0
        j.invMassB = b.isSimulated ? b.invMass : 0
        j.invInertiaB = b.isSimulated ? b.invInertia : 0
        j.offsetA = j.localAnchorA - a.localCenter
        j.offsetB = j.localAnchorB - b.localCenter
        j.centerDelta = (b.center - b.deltaPosition) - (a.center - a.deltaPosition)
        if j.kind == .mouse {
            // The target takes the place of A.
            j.invMassA = 0; j.invInertiaA = 0
            j.centerDelta = (b.center - b.deltaPosition) - j.target
        }
        if j.springHertz > 0 { j.spring = Gains(springHertz: j.springHertz, dampingRatio: j.dampingRatio, h: ctx.h) }
        if j.kind == .revolute { j.angle = j.relativeAngle(a.q, b.q, near: j.angle) }

        // An impulse is force × time: rescale when the substep length changes.
        if j.h != ctx.h {
            if j.h > 0 { j.scaleImpulses(ctx.h / j.h) }
            j.h = ctx.h
        }
        j.peakImpulse = 0
    }

    /// Once per substep, after velocities are integrated. Applies last substep's impulses again:
    /// they are nearly right already, so one iteration per substep is enough.
    static func warmStart(_ joints: Buffer<Joint>, _ bodies: UnsafeMutablePointer<Body>, _ ctx: StepContext) {
        let js = joints.ptr
        for i in 0..<joints.count where js[i].isAlive && js[i].isActive {
            if ctx.warmStarting { warmStart(&js[i], bodies) } else { js[i].clearImpulses() }
        }
    }

    /// `useBias` true in the main solve, false in the relax pass (no position correction then; springs still act).
    static func solve(_ joints: Buffer<Joint>, _ bodies: UnsafeMutablePointer<Body>, _ ctx: StepContext, useBias: Bool) {
        guard ctx.h > 0 else { return }
        let pass = Pass(useBias: useBias, h: ctx.h, invH: ctx.invH, hard: useBias ? Gains(ctx.jointSoftness) : .rigid)
        let js = joints.ptr
        for i in 0..<joints.count where js[i].isAlive && js[i].isActive {
            var p = Pair(js[i], bodies)
            switch js[i].kind {
            case .distance: solveDistance(&js[i], &p, pass)
            case .revolute: solveRevolute(&js[i], &p, pass)
            case .prismatic: solvePrismatic(&js[i], &p, pass)
            case .weld: solveWeld(&js[i], &p, pass)
            case .wheel: solveWheel(&js[i], &p, pass)
            case .mouse: solveMouse(&js[i], &p, pass)
            }
            p.store()
            if !useBias && js[i].breakForce < .infinity {
                js[i].peakImpulse = max(js[i].peakImpulse, js[i].totalImpulse.linear)
            }
        }
    }

    // MARK: - Building blocks

    struct Pass {
        let useBias: Bool
        let h: Float
        let invH: Float
        /// For constraints that must hold exactly: soft while correcting position, then rigid.
        /// The softness matters: without its decay, heavy chains and closed loops gain energy.
        let hard: Gains
    }

    /// Working copy of the two bodies. Positive impulses push B along the direction and A against it.
    struct Pair {
        let a: UnsafeMutablePointer<Body>
        let b: UnsafeMutablePointer<Body>
        var vA: Vec2, vB: Vec2
        var wA: Float, wB: Float
        let mA: Float, iA: Float, mB: Float, iB: Float
        /// Anchors from the centers of mass, in world axes.
        let rA: Vec2, rB: Vec2
        /// From anchor A to anchor B.
        let d: Vec2

        @inline(__always) init(_ j: Joint, _ bodies: UnsafeMutablePointer<Body>) {
            a = bodies + Int(j.bodyA); b = bodies + Int(j.bodyB)
            vA = a.pointee.linearVelocity; wA = a.pointee.angularVelocity
            vB = b.pointee.linearVelocity; wB = b.pointee.angularVelocity
            mA = j.invMassA; iA = j.invInertiaA; mB = j.invMassB; iB = j.invInertiaB
            rA = a.pointee.q.rotate(j.offsetA)
            rB = b.pointee.q.rotate(j.offsetB)
            d = j.centerDelta + (b.pointee.deltaPosition - a.pointee.deltaPosition) + (rB - rA)
        }
        @inline(__always) func store() {
            a.pointee.linearVelocity = vA; a.pointee.angularVelocity = wA
            b.pointee.linearVelocity = vB; b.pointee.angularVelocity = wB
        }

        @inline(__always) var pointVelocity: Vec2 { (vB + cross(wB, rB)) - (vA + cross(wA, rA)) }
        @inline(__always) mutating func applyPoint(_ p: Vec2) {
            vA -= mA * p; wA -= iA * rA.cross(p)
            vB += mB * p; wB += iB * rB.cross(p)
        }
        @inline(__always) mutating func applyAngular(_ p: Float) { wA -= iA * p; wB += iB * p }

        @inline(__always) func velocity(_ l: Line) -> Float { l.axis.dot(vB - vA) + l.sB * wB - l.sA * wA }
        @inline(__always) func response(_ l: Line) -> Float { mA + mB + iA * l.sA * l.sA + iB * l.sB * l.sB }
        @inline(__always) mutating func apply(_ p: Float, _ l: Line) {
            vA -= (mA * p) * l.axis; wA -= iA * p * l.sA
            vB += (mB * p) * l.axis; wB += iB * p * l.sB
        }

        /// K of the point constraint: a symmetric 2×2 matrix.
        @inline(__always) var pointResponse: Sym2 {
            Sym2(xx: mA + mB + iA * rA.y * rA.y + iB * rB.y * rB.y,
                 xy: -iA * rA.x * rA.y - iB * rB.x * rB.y,
                 yy: mA + mB + iA * rA.x * rA.x + iB * rB.x * rB.x)
        }
        /// How fast a unit angular impulse makes the two anchors part. By symmetry also the spin
        /// caused by a unit point impulse.
        @inline(__always) var angularToPoint: Vec2 { iA * rA.leftPerp + iB * rB.leftPerp }
    }

    /// A direction of push with its lever arms about each center of mass.
    struct Line {
        let axis: Vec2
        let sA: Float, sB: Float

        /// Along the line between the anchors, which turns with them.
        @inline(__always) init(between p: Pair, _ axis: Vec2) {
            self.axis = axis; sA = p.rA.cross(axis); sB = p.rB.cross(axis)
        }
        /// Fixed to body A. As A turns it sweeps the axis past anchor B, so A's arm reaches to B's anchor.
        @inline(__always) init(onA p: Pair, _ axis: Vec2) {
            self.axis = axis; sA = (p.d + p.rA).cross(axis); sB = p.rB.cross(axis)
        }
    }

    struct Sym2 {
        var xx: Float, xy: Float, yy: Float
        /// Solves K·x = b exactly (Cramer's rule). Zero when nothing can move.
        @inline(__always) func solve(_ b: Vec2) -> Vec2 {
            let det = xx * yy - xy * xy
            guard det > 0 else { return .zero }
            return Vec2(yy * b.x - xy * b.y, xx * b.y - xy * b.x) / det
        }
    }

    @inline(__always) static func inverse(_ x: Float) -> Float { x > 0 ? 1 / x : 0 }

    /// Spring, motor and limits along one free direction (a length, a translation or an angle).
    /// They share the same direction, so all are solved as numbers and return one impulse to apply.
    /// `v` is the rate of change of `value` and `response` how much a unit impulse changes it.
    @inline(__always) static func solveFree(_ j: inout Joint, value: Float, rest: Float, v: Float, response: Float, motor: Bool, _ s: Pass) -> Float {
        var v = v, total: Float = 0
        let mass = inverse(response)
        if j.springHertz > 0 {
            // The relax pass keeps the main solve's position, so the impulse answers to the same
            // stretch in both passes and is only refined, not added twice.
            if s.useBias { j.springError = value - rest }
            let g = j.spring
            let dp = -mass * (g.velocity * v + g.position * j.springError) - g.decay * j.springImpulse
            j.springImpulse += dp; total += dp; v += response * dp
        }
        if motor {
            let limit = j.maxMotorForce * s.h
            let old = j.motorImpulse
            j.motorImpulse = max(-limit, min(limit, old - mass * (v - j.motorSpeed)))
            let dp = j.motorImpulse - old
            total += dp; v += response * dp
        }
        if j.enableLimit {
            var dp = solveLimit(&j.lowerImpulse, room: value - j.lowerLimit, v: v, mass: mass, s)
            total += dp; v += response * dp
            dp = solveLimit(&j.upperImpulse, room: j.upperLimit - value, v: -v, mass: mass, s)
            total -= dp
        }
        return total
    }

    /// A one-sided constraint. While there is room left, it allows just enough speed to use up the
    /// room this substep (speculative), so the limit is met without overshoot.
    @inline(__always) static func solveLimit(_ impulse: inout Float, room: Float, v: Float, mass: Float, _ s: Pass) -> Float {
        let old = impulse
        let dp = room > 0
            ? -mass * (v + room * s.invH)
            : -mass * (s.hard.velocity * v + s.hard.position * room) - s.hard.decay * old
        impulse = max(old + dp, 0)
        return impulse - old
    }

    /// Current direction from anchor to anchor; the last good one when they coincide.
    @inline(__always) static func distanceLine(_ j: inout Joint, _ p: Pair) -> (line: Line, length: Float) {
        let length = p.d.length
        if length > 1e-5 { j.axis = p.d / length }
        return (Line(between: p, j.axis), length)
    }

    // MARK: - The six kinds

    @inline(__always) static func warmStart(_ j: inout Joint, _ bodies: UnsafeMutablePointer<Body>) {
        var p = Pair(j, bodies)
        switch j.kind {
        case .distance:
            p.apply(j.linearImpulse.x + j.freeImpulse, distanceLine(&j, p).line)
        case .revolute:
            p.applyPoint(j.linearImpulse)
            p.applyAngular(j.freeImpulse)
        case .weld, .mouse:
            p.applyPoint(j.linearImpulse)
            p.applyAngular(j.angularImpulse)
        case .prismatic:
            let axis = p.a.pointee.q.rotate(j.localAxisA)
            p.apply(j.freeImpulse, Line(onA: p, axis))
            p.apply(j.linearImpulse.x, Line(onA: p, axis.leftPerp))
            p.applyAngular(j.angularImpulse)
        case .wheel:
            let axis = p.a.pointee.q.rotate(j.localAxisA)
            p.apply(j.freeImpulse - j.motorImpulse, Line(onA: p, axis))
            p.apply(j.linearImpulse.x, Line(onA: p, axis.leftPerp))
            p.applyAngular(j.motorImpulse)
        }
        p.store()
    }

    static func solveDistance(_ j: inout Joint, _ p: inout Pair, _ s: Pass) {
        let (line, length) = distanceLine(&j, p)
        let v = p.velocity(line), k = p.response(line)
        if j.springHertz > 0 || j.enableLimit {
            p.apply(solveFree(&j, value: length, rest: j.length, v: v, response: k, motor: false, s), line)
        } else {
            let dp = -inverse(k) * (s.hard.velocity * v + s.hard.position * (length - j.length)) - s.hard.decay * j.linearImpulse.x
            j.linearImpulse.x += dp
            p.apply(dp, line)
        }
    }

    // A hinge or slider first solves its locked directions, then drives its free one. The body
    // cannot turn about its center without moving the pin, so an impulse in the free direction
    // comes with the impulse that keeps the locked directions still. That makes the free
    // direction feel the true inertia, about the pin, and leaves the pin exactly solved.

    static func solveRevolute(_ j: inout Joint, _ p: inout Pair, _ s: Pass) {
        let k = p.pointResponse
        let dp = k.solve(-(s.hard.velocity * p.pointVelocity + s.hard.position * p.d)) - s.hard.decay * j.linearImpulse
        j.linearImpulse += dp
        p.applyPoint(dp)

        guard j.springHertz > 0 || j.enableLimit || j.enableMotor else { return }
        if j.springHertz > 0 || j.enableLimit { j.angle = j.relativeAngle(p.a.pointee.q, p.b.pointee.q, near: j.angle) }
        let c = p.angularToPoint, hold = k.solve(c)
        let turn = solveFree(&j, value: j.angle, rest: 0, v: p.wB - p.wA, response: p.iA + p.iB - c.dot(hold), motor: j.enableMotor, s)
        p.applyAngular(turn)
        j.linearImpulse -= turn * hold
        p.applyPoint(-turn * hold)
    }

    static func solvePrismatic(_ j: inout Joint, _ p: inout Pair, _ s: Pass) {
        // Sideways motion and rotation push on each other, so solve them together as a 2×2 block.
        let axis = p.a.pointee.q.rotate(j.localAxisA)
        let side = Line(onA: p, axis.leftPerp)
        if s.useBias { j.angle = j.relativeAngle(p.a.pointee.q, p.b.pointee.q, near: 0) }
        let error = Vec2(side.axis.dot(p.d), j.angle)
        let v = Vec2(p.velocity(side), p.wB - p.wA)
        let inertia = p.iA + p.iB
        let k = Sym2(xx: p.response(side), xy: p.iA * side.sA + p.iB * side.sB, yy: inertia > 0 ? inertia : 1)
        func lock(_ x: Vec2) {
            j.linearImpulse.x += x.x; j.angularImpulse += x.y
            p.apply(x.x, side)
            p.applyAngular(x.y)
        }
        lock(k.solve(-(s.hard.velocity * v + s.hard.position * error)) - s.hard.decay * Vec2(j.linearImpulse.x, j.angularImpulse))

        guard j.springHertz > 0 || j.enableLimit || j.enableMotor else { return }
        let line = Line(onA: p, axis)
        let c = Vec2(p.iA * line.sA * side.sA + p.iB * line.sB * side.sB, p.iA * line.sA + p.iB * line.sB)
        let hold = k.solve(c)
        let push = solveFree(&j, value: axis.dot(p.d), rest: 0, v: p.velocity(line), response: p.response(line) - c.dot(hold), motor: j.enableMotor, s)
        p.apply(push, line)
        lock(-push * hold)
    }

    static func solveWeld(_ j: inout Joint, _ p: inout Pair, _ s: Pass) {
        if s.useBias {
            j.linearError = p.d
            j.angle = j.relativeAngle(p.a.pointee.q, p.b.pointee.q, near: 0)
            j.angularError = j.angle
        }
        let g = j.springHertz > 0 ? j.spring : s.hard
        // Position and angle are coupled: a 3×3 block. Eliminate the angle (Schur complement),
        // solve the 2×2 rest, then put the angle back.
        let bv = -(g.velocity * p.pointVelocity + g.position * j.linearError)
        let bw = -(g.velocity * (p.wB - p.wA) + g.position * j.angularError)
        let kw = p.iA + p.iB, mw = inverse(kw)
        let c = p.angularToPoint
        var k = p.pointResponse
        k.xx -= c.x * c.x * mw; k.xy -= c.x * c.y * mw; k.yy -= c.y * c.y * mw
        let x = k.solve(bv - (bw * mw) * c)
        let dp = x - g.decay * j.linearImpulse
        let dw = mw * (bw - c.dot(x)) - g.decay * j.angularImpulse
        j.linearImpulse += dp; j.angularImpulse += dw
        p.applyPoint(dp)
        p.applyAngular(dw)
    }

    static func solveWheel(_ j: inout Joint, _ p: inout Pair, _ s: Pass) {
        if j.enableMotor {
            let limit = j.maxMotorForce * s.h, old = j.motorImpulse
            j.motorImpulse = max(-limit, min(limit, old - inverse(p.iA + p.iB) * (p.wB - p.wA - j.motorSpeed)))
            p.applyAngular(j.motorImpulse - old)
        }
        let axis = p.a.pointee.q.rotate(j.localAxisA)
        if j.springHertz > 0 || j.enableLimit {
            let line = Line(onA: p, axis)
            p.apply(solveFree(&j, value: axis.dot(p.d), rest: 0, v: p.velocity(line), response: p.response(line), motor: false, s), line)
        }
        let side = Line(onA: p, axis.leftPerp)
        let dp = -inverse(p.response(side)) * (s.hard.velocity * p.velocity(side) + s.hard.position * side.axis.dot(p.d)) - s.hard.decay * j.linearImpulse.x
        j.linearImpulse.x += dp
        p.apply(dp, side)
    }

    /// Pulls B's anchor toward the target with a spring of limited strength. A only marks the ground.
    static func solveMouse(_ j: inout Joint, _ p: inout Pair, _ s: Pass) {
        // Mild drag, so a body held off center settles instead of swinging forever.
        let fade = 1 / (1 + 2 * .pi * s.h)
        let dw = -(1 - fade) * inverse(p.iB) * p.wB - fade * j.angularImpulse
        j.angularImpulse += dw
        p.applyAngular(dw)

        // Only B's motion counts, whatever A is.
        if s.useBias { j.linearError = j.centerDelta + p.b.pointee.deltaPosition + p.rB }
        let old = j.linearImpulse
        var new = old + p.pointResponse.solve(-(j.spring.velocity * (p.vB + cross(p.wB, p.rB)) + j.spring.position * j.linearError)) - j.spring.decay * old
        let limit = j.maxForce * s.h, size = new.length
        if size > limit { new *= limit / size }
        j.linearImpulse = new
        p.applyPoint(new - old)
    }
}
