import Testing
@testable import ImpulseKit

/// Joints against theory. Every test runs whole world steps at 60 Hz.
struct JointTests {
    let g: Float = 9.81
    let dt: Float = 1 / 60

    /// A world with one fixed body, and disks that collide with nothing.
    private func makeWorld(gravity: Bool = true) -> (World, BodyID) {
        let w = World()
        w.gravity = gravity ? Vec2(0, -g) : .zero
        w.allowSleep = false
        return (w, w.addBody(BodyDef(type: .fixed)))
    }
    /// A disk of the given mass; its inertia is ½·m·r².
    private func disk(_ w: World, _ p: Vec2, mass: Float = 1, radius: Float = 0.2) -> BodyID {
        let b = w.addBody(BodyDef(position: p))
        var def = ShapeDef(density: mass / (.pi * radius * radius))
        def.filter = Filter(category: 2, mask: 0)
        w.addShape(b, .circle(radius: radius), def)
        return b
    }
    private func run(_ w: World, _ steps: Int, _ each: (Int) -> Void = { _ in }) {
        for i in 0..<steps { w.step(dt); each(i) }
    }
    private func gap(_ w: World, _ j: JointID) -> Float {
        guard let i = w.info(j) else { return .infinity }
        return (i.anchorA - i.anchorB).length
    }
    /// Mean time between upward zero crossings, in seconds.
    private func period(of x: [Float]) -> Float {
        var crossings: [Float] = []
        for i in 1..<x.count where x[i - 1] <= 0 && x[i] > 0 { crossings.append((Float(i) - x[i] / (x[i] - x[i - 1])) * dt) }
        return crossings.count < 2 ? 0 : (crossings.last! - crossings.first!) / Float(crossings.count - 1)
    }

    /// Peak heights, each from a parabola through the three samples around it.
    private func peaks(of x: [Float]) -> [Float] {
        (1..<x.count - 1).filter { x[$0] > x[$0 - 1] && x[$0] >= x[$0 + 1] && x[$0] > 1e-3 }.map { i in
            let s = 0.5 * (x[i - 1] - x[i + 1]) / (x[i - 1] - 2 * x[i] + x[i + 1])
            return x[i] - 0.25 * (x[i - 1] - x[i + 1]) * s
        }
    }

    // MARK: Periods

    @Test(arguments: [false, true]) func pendulumPeriod(hinged: Bool) {
        let (w, ground) = makeWorld()
        let swing: Float = 0.05, r: Float = 0.4
        let bob = disk(w, Vec2(_sin(swing), -_cos(swing)), radius: r)
        w.addJoint(hinged ? .hinge(w, ground, bob, at: .zero) : .rod(w, ground, bob, from: .zero, to: w.center(bob)))
        var x: [Float] = []
        run(w, 900) { _ in x.append(w.center(bob).x) }
        // On a hinge the disk turns too, so its own inertia counts.
        let expected = 2 * Float.pi * ((hinged ? 1 + 0.5 * r * r : 1) / g).squareRoot()
        #expect(abs(period(of: x) / expected - 1) < 0.01)
        #expect(abs(w.center(bob).length - 1) < 0.001)
    }

    @Test(arguments: [Float(1), 3, 5]) func springFrequency(hertz: Float) {
        let (w, ground) = makeWorld(gravity: false)
        let b = disk(w, Vec2(2, 0), mass: 3)
        var def = JointDef.spring(w, ground, b, from: .zero, to: Vec2(2, 0), hertz: hertz, dampingRatio: 0)
        def.length = 1.8
        w.addJoint(def)
        var x: [Float] = []
        run(w, 600) { _ in x.append(w.center(b).x - 1.8) }
        #expect(abs(1 / period(of: x) / hertz - 1) < 0.02)
        // No energy lost over ten seconds without a damper.
        #expect(abs(peaks(of: Array(x.suffix(62))).last! / 0.2 - 1) < 0.02)
    }

    @Test(arguments: [Float(0.05), 0.1, 0.2]) func dampingDecrement(ratio: Float) {
        let (w, ground) = makeWorld(gravity: false)
        let b = disk(w, Vec2(2, 0))
        var def = JointDef.spring(w, ground, b, from: .zero, to: Vec2(2, 0), hertz: 2, dampingRatio: ratio)
        def.length = 1.5
        w.addJoint(def)
        var x: [Float] = []
        run(w, 200) { _ in x.append(w.center(b).x - 1.5) }
        let peaks = peaks(of: x)
        #expect(peaks.count >= 3)
        guard peaks.count >= 3 else { return }
        // ln(x) by its series: ln(x) = 2·atanh((x-1)/(x+1)).
        func ln(_ x: Float) -> Float {
            let t = (x - 1) / (x + 1)
            var sum: Float = 0, power = t
            for k in 0..<40 { sum += 2 * power / Float(2 * k + 1); power *= t * t }
            return sum
        }
        let expected = 2 * Float.pi * ratio / (1 - ratio * ratio).squareRoot()
        #expect(abs(ln(peaks[0] / peaks[2]) / 2 / expected - 1) < 0.05)
    }

    @Test func softWeldFrequency() {
        let (w, ground) = makeWorld(gravity: false)
        let b = disk(w, Vec2(1, 0))
        var def = JointDef.weld(w, ground, b, at: .zero)
        def.springHertz = 2; def.dampingRatio = 0
        w.addJoint(def)
        w.setLinearVelocity(b, Vec2(0, 0.5)); w.setAngularVelocity(b, 0.5)
        var y: [Float] = []
        run(w, 600) { _ in y.append(w.center(b).y) }
        #expect(abs(1 / period(of: y) / 2 - 1) < 0.02)
    }

    /// The spring of a hinge has to swing the body about the pin, not about its center.
    @Test func hingeSpringFrequency() {
        let (w, ground) = makeWorld(gravity: false)
        let b = disk(w, Vec2(1, 0), radius: 0.5)
        var def = JointDef.hinge(w, ground, b, at: .zero)
        def.springHertz = 2; def.dampingRatio = 0
        let j = w.addJoint(def)
        w.setLinearVelocity(b, Vec2(0, 1)); w.setAngularVelocity(b, 1)
        var angle: [Float] = []
        run(w, 600) { _ in angle.append(w.info(j)!.value) }
        #expect(abs(1 / period(of: angle) / 2 - 1) < 0.02)
    }

    // MARK: Statics

    @Test func reactionForceIsWeight() {
        let (w, ground) = makeWorld()
        let a = disk(w, Vec2(0, -1), mass: 5), b = disk(w, Vec2(3, -1), mass: 5), c = disk(w, Vec2(6, 0), mass: 5)
        let rod = w.addJoint(.rod(w, ground, a, from: .zero, to: Vec2(0, -1)))
        let spring = w.addJoint(.spring(w, ground, b, from: Vec2(3, 0), to: Vec2(3, -1), hertz: 2, dampingRatio: 0.7))
        let weld = w.addJoint(.weld(w, ground, c, at: Vec2(5, 0)))
        run(w, 600)
        #expect(abs(w.info(rod)!.force / (5 * g) - 1) < 0.001)
        #expect(abs(w.info(spring)!.force / (5 * g) - 1) < 0.01)
        #expect(abs(w.info(weld)!.force / (5 * g) - 1) < 0.01)
        #expect(abs(w.info(weld)!.torque / (5 * g) - 1) < 0.01)
        // Static sag of a spring: g/ω².
        let omega = 2 * Float.pi * 2
        #expect(abs((w.info(spring)!.value - 1) / (g / omega / omega) - 1) < 0.02)
    }

    /// A weight hung below two pins, and one propped above them: the same force, stretched and squeezed.
    @Test(arguments: [Float(-1), 1]) func axialForceHasASign(side: Float) {
        let (w, ground) = makeWorld()
        w.substeps = 16
        let b = disk(w, Vec2(0, side * 1.5), mass: 10)
        let rods = [Float(-1), 1].map { w.addJoint(.rod(w, ground, b, from: Vec2($0, 0), to: Vec2(0, side * 1.5))) }
        run(w, 120)
        let steepness: Float = 1.5 / Float(3.25).squareRoot()
        for rod in rods { #expect(abs(w.info(rod)!.axialForce / (-side * 10 * g / (2 * steepness)) - 1) < 0.01) }
    }

    @Test func suspensionSag() {
        let (w, ground) = makeWorld()
        let b = disk(w, Vec2(0, 1), mass: 10)
        let j = w.addJoint(.wheel(w, b, ground, at: Vec2(0, 0), axis: Vec2(0, 1), hertz: 3, dampingRatio: 0.7))
        w.addJoint(.slider(w, ground, b, at: Vec2(0, 1), axis: Vec2(0, 1)))
        run(w, 300)
        let omega = 2 * Float.pi * 3
        #expect(abs(w.info(j)!.value / (g / omega / omega) - 1) < 0.02)
        #expect(abs(w.info(j)!.force / (10 * g) - 1) < 0.02)
    }

    @Test func hingeHoldsHeavyLoad() {
        let (w, ground) = makeWorld()
        let b = disk(w, Vec2(1, 0), mass: 1000)
        let j = w.addJoint(.hinge(w, ground, b, at: .zero))
        var worst: Float = 0
        run(w, 900) { _ in worst = max(worst, gap(w, j)) }
        #expect(worst < 0.01)
    }

    @Test func chainWithMassRatio100() {
        let (w, ground) = makeWorld()
        var previous = ground, joints: [JointID] = []
        for k in 0..<10 {
            let b = disk(w, Vec2(0, -0.5 * Float(k) - 0.25), mass: k == 9 ? 100 : 1)
            joints.append(w.addJoint(.hinge(w, previous, b, at: Vec2(0, -0.5 * Float(k)))))
            previous = b
        }
        w.setLinearVelocity(previous, Vec2(3, 0))
        var speed: Float = 0, worst: Float = 0
        run(w, 900) { _ in
            speed = max(speed, w.linearVelocity(previous).length)
            for j in joints { worst = max(worst, gap(w, j)) }
        }
        #expect(speed < 3.2)
        #expect(worst < 0.05)
    }

    // MARK: Motors and limits

    @Test func motorReachesSpeed() {
        let (w, ground) = makeWorld()
        let b = disk(w, .zero, mass: 25, radius: 0.4)   // I = 2
        var def = JointDef.hinge(w, ground, b, at: .zero)
        def.enableMotor = true; def.motorSpeed = 10; def.maxMotorForce = 4
        let j = w.addJoint(def)
        run(w, 60)
        #expect(abs(w.angularVelocity(b) - 2) < 0.02)   // torque / I · 1 s
        #expect(abs(w.info(j)!.torque - 4) < 0.01)
        run(w, 300)
        #expect(abs(w.angularVelocity(b) - 10) < 0.01)
        // Counts whole turns.
        #expect(w.info(j)!.value > 4 * .pi)
    }

    @Test func motorStallsAtMaxForce() {
        for (torque, lifts) in [(Float(9), false), (10.6, true)] {
            let (w, ground) = makeWorld()
            let b = disk(w, Vec2(1, 0))   // needs 9.81 N·m
            var def = JointDef.hinge(w, ground, b, at: .zero)
            def.enableMotor = true; def.motorSpeed = 1; def.maxMotorForce = torque
            let j = w.addJoint(def)
            run(w, 20)
            #expect(abs(w.info(j)!.torque - torque) < 0.01)
            #expect((w.info(j)!.value > 0) == lifts)
        }
    }

    @Test func hingeLimitHolds() {
        let (w, ground) = makeWorld()
        let b = disk(w, Vec2(1, 0))
        var def = JointDef.hinge(w, ground, b, at: .zero)
        def.enableLimit = true; def.lowerLimit = -0.5; def.upperLimit = 0.5
        let j = w.addJoint(def)
        var lowest: Float = 0
        run(w, 300) { _ in lowest = min(lowest, w.info(j)!.value) }
        #expect(lowest > -0.52)
        #expect(abs(w.info(j)!.value + 0.5) < 0.002)
        #expect(abs(w.info(j)!.torque / (g * _cos(0.5)) - 1) < 0.01)
    }

    @Test func hingeLimitBeyondOneTurn() {
        let (w, ground) = makeWorld(gravity: false)
        let b = disk(w, .zero)
        var def = JointDef.hinge(w, ground, b, at: .zero)
        def.enableLimit = true; def.lowerLimit = -30; def.upperLimit = 20
        def.enableMotor = true; def.motorSpeed = 5; def.maxMotorForce = 10
        let j = w.addJoint(def)
        run(w, 400)
        #expect(abs(w.info(j)!.value - 20) < 0.01)
    }

    @Test func sliderStaysOnAxis() {
        let (w, ground) = makeWorld()
        let b = disk(w, .zero, mass: 2), axis = Vec2(1, 1).normalized
        var def = JointDef.slider(w, ground, b, at: Vec2(0.5, 0), axis: axis)
        def.enableLimit = true; def.lowerLimit = -2; def.upperLimit = 1
        let j = w.addJoint(def)
        w.setAngularVelocity(b, 3)
        var offAxis: Float = 0, worst: Float = 0, lowest: Float = 0
        run(w, 300) { _ in
            let i = w.info(j)!
            offAxis = abs(axis.cross(i.anchorB - i.anchorA))
            worst = max(worst, offAxis)
            lowest = min(lowest, i.value)
        }
        #expect(worst < 0.01)   // while it slams into the stop at 5 m/s, pushed off center
        #expect(offAxis < 0.0005)
        #expect(lowest > -2.01)
        #expect(abs(w.info(j)!.value + 2) < 0.001)
        #expect(abs(w.transform(b).q.angle) < 0.001)
    }

    @Test func stringIsSlackThenTaut() {
        let (w, ground) = makeWorld()
        let b = disk(w, .zero)
        let j = w.addJoint(.string(w, ground, b, from: .zero, to: .zero, maxLength: 2))
        run(w, 20)
        #expect(w.info(j)!.force == 0)
        #expect(abs(w.linearVelocity(b).y + g / 3) < 0.05)
        run(w, 200)
        #expect(abs(w.info(j)!.value - 2) < 0.001)
        #expect(abs(w.info(j)!.force - g) < 0.01)
    }

    @Test func mousePullsToTargetWithinItsForce() {
        let (w, ground) = makeWorld()
        let b = disk(w, .zero, mass: 2)
        let j = w.addJoint(.drag(w, ground: ground, b, at: Vec2(0.1, 0), maxForce: 200))
        w.setTarget(j, Vec2(2, 1))
        run(w, 180)
        #expect(gap(w, j) < 0.02)
        let heavy = disk(w, Vec2(9, 0), mass: 30)
        let weak = w.addJoint(.drag(w, ground: ground, heavy, at: Vec2(9, 0), maxForce: 200))
        run(w, 30)
        #expect(abs(w.info(weak)!.force - 200) < 0.1)
        #expect(abs(w.linearVelocity(heavy).y + 0.5 * (g - 200 / 30)) < 0.1)
    }

    // MARK: Conservation and odd input

    @Test func springConservesMomentum() {
        let (w, _) = makeWorld(gravity: false)
        let a = disk(w, Vec2(-1, 0), mass: 1, radius: 0.5), b = disk(w, Vec2(1, 0.2), mass: 4, radius: 0.5)
        w.setLinearVelocity(a, Vec2(1, 2)); w.setLinearVelocity(b, Vec2(-0.25, 0.5)); w.setAngularVelocity(b, 2)
        w.addJoint(.spring(w, a, b, from: Vec2(-0.7, 0.3), to: Vec2(0.5, 0), hertz: 2, dampingRatio: 0.1))
        func momentum() -> (Vec2, Float) {
            var linear = Vec2.zero, angular: Float = 0
            for (id, m) in [(a, Float(1)), (b, 4)] {
                let p = m * w.linearVelocity(id)
                linear += p
                angular += w.center(id).cross(p) + 0.125 * m * w.angularVelocity(id)
            }
            return (linear, angular)
        }
        let before = momentum()
        run(w, 300)
        let after = momentum()
        #expect((after.0 - before.0).length < 1e-3)
        #expect(abs(after.1 - before.1) < 0.02)
    }

    @Test(arguments: [Float(0), 3]) func coincidentAnchors(hertz: Float) {
        let (w, _) = makeWorld(gravity: false)
        let a = disk(w, .zero), b = disk(w, .zero)
        var def = JointDef.spring(w, a, b, from: .zero, to: .zero, hertz: hertz, dampingRatio: 1)
        def.length = 1
        let j = w.addJoint(def)
        run(w, 200)
        #expect(abs(w.info(j)!.value - 1) < 0.01)
    }

    /// A mesh of undamped springs far stiffer than the time step can resolve.
    @Test func stiffSpringNetStaysBounded() {
        let (w, _) = makeWorld(gravity: false)
        let ids = (0..<25).map { (i: Int) -> BodyID in disk(w, Vec2(0.5 * Float(i % 5), 0.5 * Float(i / 5))) }
        func link(_ i: Int, _ k: Int) { w.addJoint(.spring(w, ids[i], ids[k], from: w.center(ids[i]), to: w.center(ids[k]), hertz: 1000, dampingRatio: 0)) }
        for y in 0..<5 { for x in 0..<5 {
            let i = y * 5 + x
            if x < 4 { link(i, i + 1) }
            if y < 4 { link(i, i + 5) }
            if x < 4 && y < 4 { link(i, i + 6); link(i + 1, i + 5) }
        } }
        w.setLinearVelocity(ids[0], Vec2(-5, -5))
        run(w, 600)
        #expect(ids.allSatisfy { w.linearVelocity($0).length < 8 })
    }

    /// Closed loops with a 100:1 mass ratio, the hardest case for this solver.
    @Test(arguments: [JointDef.Kind.weld, .revolute]) func heavyGridComesToRest(kind: JointDef.Kind) {
        let (w, ground) = makeWorld()
        let ids = (0..<36).map { (i: Int) -> BodyID in
            let x = i % 6, y = i / 6
            let mass: Float = (x + y) % 7 == 3 ? 100 : 1
            return disk(w, Vec2(Float(x), -Float(y)), mass: mass, radius: 0.5)
        }
        func link(_ i: Int, _ k: Int) {
            let at = 0.5 * (w.center(ids[i]) + w.center(ids[k]))
            w.addJoint(kind == .weld ? .weld(w, ids[i], ids[k], at: at) : .hinge(w, ids[i], ids[k], at: at))
        }
        for y in 0..<6 { for x in 0..<6 {
            if x < 5 { link(y * 6 + x, y * 6 + x + 1) }
            if y < 5 { link(y * 6 + x, y * 6 + x + 6) }
        } }
        w.addJoint(.hinge(w, ground, ids[0], at: Vec2(0, 0.5)))
        w.addJoint(.hinge(w, ground, ids[5], at: Vec2(5, 0.5)))
        run(w, 600)
        #expect(ids.allSatisfy { w.linearVelocity($0).length < 0.05 })
        var widest: Float = 0
        w.forEachJoint { _, i in widest = max(widest, (i.anchorA - i.anchorB).length) }
        #expect(widest < 0.08)
    }

    // MARK: Bookkeeping

    @Test func breaksAtItsLoad() {
        for (limit, holds) in [(Float(49.5), true), (48.5, false)] {   // the load is 49.05 N
            let (w, ground) = makeWorld()
            let b = disk(w, Vec2(0, -1), mass: 5)
            var def = JointDef.rod(w, ground, b, from: .zero, to: Vec2(0, -1))
            def.breakForce = limit
            let j = w.addJoint(def)
            var broken: [JointID] = []
            run(w, 60) { _ in broken += w.brokenJoints }
            #expect(w.isValid(j) == holds)
            #expect(broken == (holds ? [] : [j]))
        }
    }

    @Test func handlesAndLists() {
        let (w, ground) = makeWorld()
        let b = (0..<4).map { disk(w, Vec2(Float($0), 0)) }
        let j = b.map { w.addJoint(.hinge(w, ground, $0, at: .zero)) }
        let link = w.addJoint(.hinge(w, b[0], b[1], at: .zero))
        #expect(w.jointForbidsCollision(b[1].index, b[0].index))
        #expect(!w.jointForbidsCollision(b[1].index, b[2].index))
        w.removeJoint(link)
        #expect(!w.jointForbidsCollision(b[1].index, b[0].index))
        let again = w.addJoint(.hinge(w, b[2], b[3], at: .zero))
        #expect(again.index == link.index && again != link)
        #expect(!w.isValid(link) && w.info(link) == nil)
        w.setMotor(link, enabled: true, speed: 1, maxForce: 1)
        w.removeJoint(link)
        #expect(w.isValid(again))
        w.removeBody(b[2])
        #expect(!w.isValid(again) && !w.isValid(j[2]))
        #expect(w.isValid(j[0]) && w.isValid(j[1]) && w.isValid(j[3]))
        var alive = 0
        w.forEachJoint { _, _ in alive += 1 }
        #expect(alive == 3 && w.jointCount == 3)
        // A joint to a removed body, or from a body to itself, is refused.
        #expect(!w.isValid(w.addJoint(JointDef(kind: .weld, bodyA: b[2], bodyB: b[0]))))
        #expect(!w.isValid(w.addJoint(JointDef(kind: .weld, bodyA: b[0], bodyB: b[0]))))
    }

    /// A new joint stops a contact that already exists, and removing it brings the contact back.
    @Test func jointTurnsCollisionOffAndOn() {
        let w = World()
        w.gravity = .zero
        let a = w.addBody(), b = w.addBody(BodyDef(position: Vec2(0.95, 0)))
        w.addShape(a, .box(width: 1, height: 1)); w.addShape(b, .box(width: 1, height: 1))
        func touching() -> Int { var n = 0; w.forEachContact { _ in n += 1 }; return n }
        w.step(dt)
        #expect(touching() == 1)
        let j = w.addJoint(.weld(w, a, b, at: Vec2(0.5, 0)))
        w.step(dt); w.step(dt)
        #expect(touching() == 0)
        w.removeJoint(j)
        w.step(dt); w.step(dt)
        #expect(touching() == 1)
    }

    // MARK: Assemblies

    @Test func ropeCarriesHeavyLoad() {
        let (w, ground) = makeWorld()
        let load = disk(w, Vec2(4, 0), mass: 50, radius: 0.5)
        let rope = w.addRope(from: .zero, to: Vec2(4, 0), segments: 16, thickness: 0.08, anchorA: ground, anchorB: load)
        #expect(rope.bodies.count == 16)
        var longest: Float = 0
        run(w, 600) { _ in longest = max(longest, w.transform(load).p.length) }
        #expect(longest < 4.05)
    }

    @Test func bridgeAndRagdollSettle() {
        let (w, ground) = makeWorld()
        w.allowSleep = true
        let bridge = w.addBridge(from: Vec2(-4, 0), to: Vec2(4, 0), planks: 16, ground: ground)
        let doll = w.addRagdoll(at: Vec2(0, 3))
        run(w, 1200)
        #expect(doll.bodies.allSatisfy { w.linearVelocity($0).length < 0.3 })
        #expect((bridge.joints + doll.joints).allSatisfy { gap(w, $0) < 0.03 })
        #expect(w.center(bridge.planks[8]).y > -2)
    }

    @Test func carDrives() {
        let (w, ground) = makeWorld()
        var floor = ShapeDef(); floor.friction = 1
        w.addShape(ground, .segment(from: Vec2(-50, 0), to: Vec2(200, 0)), floor)
        let car = w.addCar(at: Vec2(0, 0.8))
        run(w, 60)
        #expect(abs(w.center(car.chassis).x) < 0.1)
        car.drive(w, throttle: 1)
        run(w, 180)
        #expect(w.linearVelocity(car.chassis).x > 5)
        #expect(abs(w.transform(car.chassis).q.angle) < 0.3)
        car.brake(w)
        run(w, 300)
        #expect(w.linearVelocity(car.chassis).length < 0.1)
    }
}
