import Testing
@testable import ImpulseKit

/// Physics against theory. Lengths in meters, 60 steps per second.
struct DynamicsTests {
    let dt: Float = 1 / 60
    let g: Float = 9.81

    private func worldWithGround(friction: Float = 0.6, restitution: Float = 0) -> (World, BodyID) {
        let w = World(), ground = w.addBody(BodyDef(type: .fixed))
        w.addShape(ground, .box(width: 100, height: 1, center: Vec2(0, -0.5)), ShapeDef(friction: friction, restitution: restitution))
        return (w, ground)
    }
    @discardableResult
    private func addBox(_ w: World, _ p: Vec2, size: Float = 1, angle: Float = 0, _ def: ShapeDef = ShapeDef()) -> BodyID {
        let b = w.addBody(BodyDef(position: p, angle: angle))
        w.addShape(b, .box(width: size, height: size), def)
        return b
    }
    private func run(_ w: World, seconds: Float) { for _ in 0..<Int((seconds * 60).rounded()) { w.step(dt) } }

    // MARK: Motion

    @Test func freeFall() {
        let w = World(), b = addBox(w, Vec2(0, 100))
        run(w, seconds: 2)
        // Semi-implicit Euler falls ½·g·t·(t + h), with h the substep.
        let h = dt / 4
        #expect(abs(w.linearVelocity(b).y + g * 2) < 1e-2)
        #expect(abs(w.transform(b).p.y - (100 - 0.5 * g * 2 * (2 + h))) < 1e-2)
    }

    @Test func dampingDecaysExponentially() {
        let w = World()
        w.gravity = .zero
        var def = BodyDef()
        def.linearVelocity = Vec2(10, 0); def.linearDamping = 1
        let b = w.addBody(def)
        run(w, seconds: 1)
        #expect(abs(w.linearVelocity(b).x - 10 * 0.36788) < 0.02) // e⁻¹
    }

    @Test func forceActsForOneStepAndThenClears() {
        let w = World()
        w.gravity = .zero
        let b = addBox(w, .zero) // 1 kg
        w.applyForce(b, Vec2(60, 0))
        w.step(dt)
        #expect(abs(w.linearVelocity(b).x - 1) < 1e-5)
        w.step(dt)
        #expect(abs(w.linearVelocity(b).x - 1) < 1e-5)
    }

    @Test func offCenterImpulseSpins() {
        let w = World()
        w.gravity = .zero
        let b = addBox(w, .zero) // inertia 1/6
        w.applyImpulse(b, Vec2(0, 2), at: Vec2(0.5, 0))
        #expect(abs(w.linearVelocity(b).y - 2) < 1e-5)
        #expect(abs(w.angularVelocity(b) - 6) < 1e-3)
    }

    // MARK: Collisions

    @Test func elasticCollisionSwapsVelocities() {
        let w = World()
        w.gravity = .zero
        let def = ShapeDef(friction: 0, restitution: 1)
        let a = w.addBody(BodyDef(position: Vec2(-2, 0))), b = w.addBody(BodyDef(position: Vec2(2, 0)))
        w.addShape(a, .circle(radius: 0.5), def); w.addShape(b, .circle(radius: 0.5), def)
        w.setLinearVelocity(a, Vec2(3, 0)); w.setLinearVelocity(b, Vec2(-2, 0))
        let before = w.kineticEnergy()
        run(w, seconds: 2)
        #expect(abs(w.linearVelocity(a).x + 2) < 1e-3)
        #expect(abs(w.linearVelocity(b).x - 3) < 1e-3)
        #expect(abs(w.kineticEnergy() - before) < 1e-2 * before)
    }

    @Test func momentumIsConservedInAPileUp() {
        let w = World()
        w.gravity = .zero
        var ids: [BodyID] = []
        for i in 0..<20 {
            let b = addBox(w, Vec2(Float(i % 5) * 1.5, Float(i / 5) * 1.5), size: 1, angle: Float(i))
            w.setLinearVelocity(b, Vec2(Float(2 - i % 5) * 3, Float(2 - i / 5) * 4))
            ids.append(b)
        }
        func momentum() -> Vec2 { ids.reduce(.zero) { $0 + w.mass($1) * w.linearVelocity($1) } }
        let before = momentum(), energy = w.kineticEnergy()
        run(w, seconds: 1)
        #expect((momentum() - before).length < 1e-2)
        #expect(w.kineticEnergy() < energy)
    }

    @Test(arguments: [Float(0.25), 0.5, 0.8])
    func bounceHeightIsRestitutionSquared(e: Float) {
        let (w, _) = worldWithGround()
        let b = w.addBody(BodyDef(position: Vec2(0, 4.5))) // falls 4 m
        w.addShape(b, .circle(radius: 0.5), ShapeDef(restitution: e))
        var top: Float = 0, bounced = false
        for _ in 0..<150 {
            w.step(dt)
            if w.linearVelocity(b).y > 0 { bounced = true }
            if bounced { top = max(top, w.transform(b).p.y - 0.5) }
        }
        #expect(abs(top - e * e * 4) < 0.05 * 4 * e)
    }

    @Test func restingPenetrationStaysNearSlop() {
        let (w, _) = worldWithGround()
        let b = addBox(w, Vec2(0, 0.6))
        run(w, seconds: 3)
        #expect(w.transform(b).p.y - 0.5 > -K.linearSlop)
        #expect(w.transform(b).p.y - 0.5 < 0.001)
    }

    // MARK: Friction

    /// A box on a slope of `angle`, after one second. Returns the distance slid.
    private func slide(angle: Float, friction: Float) -> Float {
        let w = World(), ground = w.addBody(BodyDef(type: .fixed, angle: -angle))
        w.addShape(ground, .box(width: 100, height: 1, center: Vec2(0, -0.5)), ShapeDef(friction: friction))
        let up = Rot(-angle).rotate(Vec2(0, 1)), down = Rot(-angle).rotate(Vec2(1, 0))
        let b = addBox(w, 0.5 * up, angle: -angle, ShapeDef(friction: friction))
        let start = w.center(b)
        run(w, seconds: 1)
        return (w.center(b) - start).dot(down)
    }
    @Test func boxSticksBelowTheFrictionAngle() {
        #expect(abs(slide(angle: 0.45, friction: 0.5)) < 0.005) // tan 0.45 = 0.483
    }
    @Test func boxSlidesAboveTheFrictionAngle() {
        let angle: Float = 0.6, mu: Float = 0.3
        let expected = 0.5 * g * (_sin(angle) - mu * _cos(angle))
        #expect(abs(slide(angle: angle, friction: mu) - expected) < 0.02 * expected)
    }

    // MARK: Stacking and sleeping

    @Test func stackOfTenStandsAndSleeps() {
        let (w, _) = worldWithGround()
        let boxes = (0..<10).map { addBox(w, Vec2(0, 0.5 + Float($0))) }
        run(w, seconds: 5)
        for (i, b) in boxes.enumerated() {
            #expect(abs(w.transform(b).p.x) < 0.05)
            #expect(abs(w.transform(b).p.y - (0.5 + Float(i))) < 0.1)
            #expect(!w.isAwake(b))
        }
    }

    @Test func pyramidStandsSleepsAndThenCostsNothing() {
        let (w, _) = worldWithGround()
        let rows = 12
        var top = BodyID(index: 0, generation: 0)
        for r in 0..<rows { for c in 0..<(rows - r) {
            top = addBox(w, Vec2((Float(c) - 0.5 * Float(rows - r)) * 1.05, 0.5 + Float(r)))
        } }
        run(w, seconds: 5)
        #expect(abs(w.transform(top).p.y - (Float(rows) - 0.5)) < 0.15)
        #expect(w.stats.awakeBodies == 0)
        #expect(w.contacts.awake.count == 0)
        #expect(w.stats.contacts > 100)
        // Every sleeper is still there and wakes with its island.
        w.wake(top)
        #expect(w.awakeBodies.count == rows * (rows + 1) / 2)
    }

    @Test func removingTheBottomWakesTheStack() {
        let (w, _) = worldWithGround()
        let boxes = (0..<4).map { addBox(w, Vec2(0, 0.5 + Float($0))) }
        run(w, seconds: 3)
        #expect(!w.isAwake(boxes[3]))
        w.removeBody(boxes[0])
        #expect(w.isAwake(boxes[3]))
        run(w, seconds: 2)
        #expect(abs(w.transform(boxes[3]).p.y - 2.5) < 0.05)
    }

    @Test func removingTheGroundWakesWhatRestedOnIt() {
        let (w, ground) = worldWithGround()
        let b = addBox(w, Vec2(0, 0.5))
        run(w, seconds: 2)
        #expect(!w.isAwake(b))
        w.removeBody(ground)
        run(w, seconds: 1)
        #expect(w.transform(b).p.y < -3)
    }

    @Test func separateIslandsSleepSeparately() {
        let (w, _) = worldWithGround()
        let a = addBox(w, Vec2(-10, 0.5)), b = addBox(w, Vec2(10, 0.5))
        run(w, seconds: 2)
        w.applyImpulse(a, Vec2(0, 5))
        w.step(dt)
        #expect(w.isAwake(a) && !w.isAwake(b))
        #expect(w.stats.islands == 1)
    }

    @Test func fallingBodyWakesSleeper() {
        let (w, _) = worldWithGround()
        let a = addBox(w, Vec2(0, 0.5))
        run(w, seconds: 2)
        #expect(!w.isAwake(a))
        addBox(w, Vec2(0.3, 3))
        run(w, seconds: 0.7)
        #expect(w.isAwake(a))
    }

    @Test func slowPlatformKeepsItsLoadAwake() {
        let w = World(), platform = w.addBody(BodyDef(type: .kinematic))
        w.addShape(platform, .box(width: 4, height: 1, center: Vec2(0, -0.5)))
        w.setLinearVelocity(platform, Vec2(0.02, 0)) // slower than the sleep speed
        let b = addBox(w, Vec2(0, 0.5))
        run(w, seconds: 5)
        #expect(abs(w.transform(b).p.x - 0.1) < 0.01)
    }

    // MARK: Fast bodies

    @Test(arguments: [Float(20), 200, 900])
    func fastBallStopsAtThinWall(speed: Float) {
        let w = World()
        w.gravity = .zero
        let wall = w.addBody(BodyDef(type: .fixed))
        w.addShape(wall, .segment(from: Vec2(0, -5), to: Vec2(0, 5)))
        let b = w.addBody(BodyDef(position: Vec2(-7.3, 0.2)))
        w.addShape(b, .circle(radius: 0.1))
        w.setLinearVelocity(b, Vec2(speed, 0))
        run(w, seconds: 1)
        #expect(w.transform(b).p.x < 0)
        #expect(w.contactEvents.isEmpty)
    }

    @Test func fastBoxStopsAtThinFloorAtAnyAngle() {
        for i in 0..<8 {
            let w = World(), floor = w.addBody(BodyDef(type: .fixed))
            w.addShape(floor, .segment(from: Vec2(-50, 0), to: Vec2(50, 0)))
            let b = addBox(w, Vec2(0, 5), size: 0.3, angle: Float(i) * 0.7)
            w.setLinearVelocity(b, Vec2(Float(i) * 10, -150)); w.setAngularVelocity(b, Float(i) * 10)
            run(w, seconds: 0.5)
            #expect(w.transform(b).p.y > 0)
        }
    }

    @Test func bulletHitsMovingBody() {
        for isBullet in [true, false] {
            let w = World()
            w.gravity = .zero
            let plank = w.addBody(BodyDef(position: .zero))
            w.addShape(plank, .box(width: 0.05, height: 2))
            var def = BodyDef(position: Vec2(-5, 0))
            def.isBullet = isBullet; def.linearVelocity = Vec2(150, 0)
            let b = w.addBody(def)
            w.addShape(b, .circle(radius: 0.05), ShapeDef(density: 10))
            run(w, seconds: 0.2)
            #expect((w.linearVelocity(plank).x > 1) == isBullet) // The slow way misses it.
        }
    }

    /// The hard case: a thin rod touches with one tip and swings its other end toward the wall.
    @Test(arguments: [Float(10), 50, 200])
    func thinSpinningRodDoesNotCrossThinWall(speed: Float) {
        var x: UInt32 = 5
        func random() -> Float { x = x &* 1_664_525 &+ 1_013_904_223; return Float(x >> 8) / Float(1 << 24) }
        var crossed = 0
        for _ in 0..<60 {
            let w = World()
            w.gravity = .zero
            let wall = w.addBody(BodyDef(type: .fixed))
            w.addShape(wall, .segment(from: Vec2(0, -200), to: Vec2(0, 200)))
            let rod = w.addBody(BodyDef(position: Vec2(-1 - random(), 0), angle: 6 * random()))
            w.addShape(rod, .box(width: 1, height: 0.05))
            w.setLinearVelocity(rod, Vec2(speed, speed * (random() - 0.5)))
            w.setAngularVelocity(rod, 60 * (2 * random() - 1))
            for _ in 0..<Int(20 + 150 / speed) { w.step(dt) }
            if w.center(rod).x > 0 { crossed += 1 }
        }
        #expect(crossed == 0)
    }

    /// The sweep must not hold up what merely slides or rolls along a floor.
    @Test(arguments: [Float(10), 60])
    func slidingAndRollingFastIsNotHeldUp(speed: Float) {
        let w = World(), floor = w.addBody(BodyDef(type: .fixed))
        w.addShape(floor, .segment(from: Vec2(-50, 0), to: Vec2(150, 0)), ShapeDef(friction: 0))
        let shapes: [ConvexShape] = [.box(width: 1, height: 1), .box(width: 1, height: 0.05), .circle(radius: 0.2)]
        for (i, shape) in shapes.enumerated() {
            var def = ShapeDef()
            def.filter = Filter(category: 2, mask: 1) // They ignore each other.
            let b = w.addBody(BodyDef(position: Vec2(0, 0.5 * (shape.aabb(.identity).upper.y - shape.aabb(.identity).lower.y))))
            w.addShape(b, shape, def)
            w.setLinearVelocity(b, Vec2(speed, 0))
            if i == 2 { w.setAngularVelocity(b, -speed / 0.2) }
        }
        run(w, seconds: 1)
        w.forEachShape { if $0.bodyType == .dynamic {
            #expect(abs($0.transform.p.x - speed) < 0.01 * speed)
            #expect($0.transform.p.y > 0 && $0.transform.p.y < 0.6)
        } }
    }

    @Test func flushTilesFeelLikeOneFloor() {
        for (i, shape) in [ConvexShape.box(width: 0.4, height: 0.4), .circle(radius: 0.2)].enumerated() {
            for speed in [Float(1), 4, 10] {
                let w = World(), floor = w.addBody(BodyDef(type: .fixed))
                for k in 0..<40 {
                    let x = Float(k)
                    w.addShape(floor, i == 0 ? .box(width: 1, height: 1, center: Vec2(x, -0.5)) : .segment(from: Vec2(x, 0), to: Vec2(x + 1, 0)), ShapeDef(friction: 0))
                }
                let b = w.addBody(BodyDef(position: Vec2(2, 0.2)))
                w.addShape(b, shape)
                w.setLinearVelocity(b, Vec2(speed, 0))
                run(w, seconds: 3)
                #expect(abs(w.linearVelocity(b).x - speed) < 0.01 * speed)
                #expect(abs(w.transform(b).p.y - 0.2) < 0.005)
            }
        }
    }

    /// But a hidden face for one part of a body is a real wall for another.
    @Test func hookHangsOnToAnEdge() {
        let w = World(), shelf = w.addBody(BodyDef(type: .fixed))
        w.addShape(shelf, .box(width: 2, height: 1, center: Vec2(-1, -0.5)))
        let hook = w.addBody(BodyDef(position: Vec2(0, 0)))
        w.addShape(hook, .box(width: 1.2, height: 0.2, center: Vec2(-0.4, 0.1)))
        w.addShape(hook, .box(width: 0.2, height: 1, center: Vec2(0.1, -0.4)))
        w.setLinearVelocity(hook, Vec2(-3, 0))
        run(w, seconds: 2)
        #expect(abs(w.transform(hook).p.x) < 0.02 && abs(w.transform(hook).p.y) < 0.02)
    }

    // MARK: Events

    @Test func sensorReportsEnterAndLeave() {
        let w = World(), zone = w.addBody(BodyDef(type: .fixed))
        var def = ShapeDef()
        def.isSensor = true
        w.addShape(zone, .box(width: 2, height: 1), def)
        let b = w.addBody(BodyDef(position: Vec2(0, 3)))
        let ball = w.addShape(b, .circle(radius: 0.25))
        var kinds: [ContactEvent.Kind] = []
        for _ in 0..<120 {
            w.step(dt)
            for e in w.contactEvents { kinds.append(e.kind); #expect(e.shapeA == ball || e.shapeB == ball) }
        }
        #expect(kinds == [.sensorBegin, .sensorEnd])
        #expect(w.linearVelocity(b).y < -15) // Went through unhindered.
    }

    @Test func landingReportsBeginHitAndEnd() {
        let (w, _) = worldWithGround()
        let b = addBox(w, Vec2(0, 2.5)) // Hits at √(2·g·2) = 6.26 m/s.
        var begins = 0, hit: Float = 0
        for _ in 0..<90 {
            w.step(dt)
            for e in w.contactEvents {
                if e.kind == .begin { begins += 1 }
                if e.kind == .hit { hit = max(hit, e.speed); #expect(abs(e.point.y) < 0.02) }
            }
        }
        #expect(begins == 1)
        #expect(abs(hit - 6.26) < 0.2)
        w.removeBody(b)
        w.step(dt)
        #expect(w.contactEvents.map(\.kind) == [.end])
    }

    // MARK: Handles, mass, types, filters

    @Test func staleHandlesAreHarmless() {
        let w = World()
        let a = addBox(w, Vec2(1, 2))
        let s = w.addShape(a, .circle(radius: 1))
        w.removeBody(a)
        #expect(!w.isValid(a) && !w.isValid(s))
        let b = addBox(w, Vec2(3, 4)) // Takes the same slot.
        #expect(b.index == a.index && b != a)
        w.setTransform(a, position: .zero, angle: 1); w.setLinearVelocity(a, Vec2(9, 9)); w.applyImpulse(a, Vec2(9, 9))
        w.removeBody(a); w.removeShape(s); w.setType(a, .fixed); w.addShape(a, .circle(radius: 1))
        #expect(w.transform(a) == .identity && w.mass(a) == 0 && w.linearVelocity(a) == .zero)
        #expect(w.transform(b).p == Vec2(3, 4) && w.linearVelocity(b) == .zero && w.mass(b) == 1)
        w.step(dt)
        #expect(w.stats.bodies == 1 && w.stats.shapes == 1)
    }

    @Test func compoundMass() {
        // Two unit boxes, 1 kg and 3 kg, 2 m apart: a dumbbell.
        let w = World(), b = w.addBody(BodyDef(position: Vec2(5, 5), angle: .pi / 2))
        w.addShape(b, .box(width: 1, height: 1, center: Vec2(-1, 0)), ShapeDef(density: 1))
        let heavy = w.addShape(b, .box(width: 1, height: 1, center: Vec2(1, 0)), ShapeDef(density: 3))
        #expect(abs(w.mass(b) - 4) < 1e-4)
        #expect((w.center(b) - Vec2(5, 5.5)).length < 1e-4) // 0.5 along local x, turned by 90°.
        // Boxes about their own centers, plus reduced mass × distance².
        #expect(abs(w.inertia(b) - (4.0 / 6 + 0.75 * 4)) < 1e-3)
        #expect((w.transform(b).p - Vec2(5, 5)).length < 1e-4)
        w.removeShape(heavy)
        #expect(abs(w.mass(b) - 1) < 1e-4)
        #expect((w.center(b) - Vec2(5, 4)).length < 1e-4)
    }

    @Test func compoundRestsOnBothParts() {
        let (w, _) = worldWithGround()
        let b = w.addBody(BodyDef(position: Vec2(0, 1)))
        w.addShape(b, .box(width: 1, height: 1, center: Vec2(-1, 0)))
        w.addShape(b, .circle(radius: 0.5, center: Vec2(1, 0)), ShapeDef(density: 5))
        run(w, seconds: 3)
        #expect(abs(w.transform(b).p.y - 0.5) < 0.01 && abs(w.transform(b).q.s) < 0.005)
        #expect(!w.isAwake(b))
    }

    @Test func changingTypeDropsAndHolds() {
        let (w, _) = worldWithGround()
        let b = addBox(w, Vec2(0, 5))
        w.setType(b, .fixed)
        let c = addBox(w, Vec2(0, 6))
        run(w, seconds: 2)
        #expect(w.transform(b).p.y == 5 && w.mass(b) == 0)
        #expect(abs(w.transform(c).p.y - 6) < 0.01 && !w.isAwake(c))
        w.setType(b, .dynamic)
        run(w, seconds: 3)
        #expect(abs(w.transform(b).p.y - 0.5) < 0.02 && abs(w.transform(c).p.y - 1.5) < 0.02)
    }

    @Test func filteredShapesPassThrough() {
        let (w, _) = worldWithGround()
        var def = ShapeDef()
        def.filter = Filter(category: 2, mask: 4)
        let b = addBox(w, Vec2(0, 1), def)
        run(w, seconds: 1)
        #expect(w.transform(b).p.y < -1 && w.stats.contacts == 0)
    }

    @Test func oddInputStaysFinite() {
        let (w, ground) = worldWithGround()
        for _ in 0..<5 { w.addShape(w.addBody(BodyDef(position: Vec2(0, 0.5))), .circle(radius: 0.5)) } // coincident
        w.addShape(w.addBody(BodyDef(position: Vec2(3, 1))), .circle(radius: 0))
        w.addShape(w.addBody(BodyDef(position: Vec2(4, 1))), .box(width: 0, height: 0), ShapeDef(density: 0))
        let none = w.addBody(BodyDef(position: Vec2(6, 1)))
        w.step(0); w.step(-1); w.step(.nan)
        w.applyForce(none, Vec2(.nan, 0))
        w.explode(at: Vec2(0, 0.5), radius: 3, impulsePerMeter: 1e6)
        w.addShape(ground, .circle(radius: 1, center: Vec2(0, 0.5)))
        run(w, seconds: 1)
        w.forEachShape { #expect($0.transform.p.x.isFinite && $0.transform.p.y.isFinite && $0.transform.q.c.isFinite) }
    }

    // MARK: Determinism

    @Test func sameInputsGiveSameBits() {
        func simulate() -> [Float] {
            let (w, _) = worldWithGround()
            var ids: [BodyID] = []
            for i in 0..<60 {
                let b = w.addBody(BodyDef(position: Vec2(Float(i % 6) * 1.1 + 0.05 * Float(i % 7), 1 + Float(i / 6) * 1.2), angle: Float(i)))
                switch i % 3 {
                case 0: w.addShape(b, .box(width: 1, height: 0.6))
                case 1: w.addShape(b, .circle(radius: 0.5))
                default: w.addShape(b, .capsule(from: Vec2(-0.3, 0), to: Vec2(0.3, 0), radius: 0.2))
                }
                ids.append(b)
            }
            for step in 0..<240 {
                if step == 100 { for i in stride(from: 0, to: 60, by: 7) { w.removeBody(ids[i]) } }
                if step == 120 { w.explode(at: Vec2(3, 0), radius: 5, impulsePerMeter: 10) }
                w.step(dt)
            }
            return ids.flatMap { id -> [Float] in let t = w.transform(id); return [t.p.x, t.p.y, t.q.c, t.q.s] }
        }
        #expect(simulate().map(\.bitPattern) == simulate().map(\.bitPattern))
    }

    @Test func pairSetMatchesSet() {
        let set = PairSet()
        var reference = Set<UInt64>(), x: UInt32 = 1
        for _ in 0..<20_000 {
            x = x &* 1_664_525 &+ 1_013_904_223
            let key = PairSet.key(Int32(x >> 28), Int32(16 + (x >> 20) & 127))
            if x & 0x10000 == 0 { set.insert(key); reference.insert(key) } else { set.remove(key); reference.remove(key) }
        }
        #expect(set.count == reference.count)
        for a in 0..<16 { for b in 16..<144 {
            let key = PairSet.key(Int32(a), Int32(b))
            #expect(set.contains(key) == reference.contains(key))
        } }
    }

    // MARK: Queries

    @Test func rayFindsNearestAndSkipsSensors() throws {
        let w = World(), a = addBox(w, Vec2(5, 0)), sensorBody = w.addBody(BodyDef(type: .fixed))
        addBox(w, Vec2(8, 0))
        var def = ShapeDef()
        def.isSensor = true
        w.addShape(sensorBody, .box(width: 1, height: 1, center: Vec2(2, 0)), def)
        let hit = try #require(w.rayCast(from: .zero, to: Vec2(10, 0)))
        #expect(w.body(of: hit.shape) == a)
        #expect(abs(hit.fraction - 0.45) < 1e-4 && (hit.normal - Vec2(-1, 0)).length < 1e-4)
        #expect(w.rayCast(from: .zero, to: Vec2(10, 0), mask: 2) == nil)
        #expect(w.rayCast(from: .zero, to: Vec2(0, 10)) == nil)
    }

    @Test func pickingAndExploding() {
        let (w, ground) = worldWithGround()
        let a = addBox(w, Vec2(0, 0.5)), b = addBox(w, Vec2(0.5, 0.5))
        #expect(w.body(at: Vec2(0.3, 0.5)) == b) // Both are there; the later one is on top.
        #expect(w.body(at: Vec2(-0.6, 0.5)) == nil)
        #expect(w.body(at: Vec2(-0.6, 0.5), radius: 0.2) == a)
        #expect(w.body(at: Vec2(20, -0.5)) == nil)
        w.explode(at: Vec2(-1, 0.5), radius: 10, impulsePerMeter: 5)
        #expect(w.linearVelocity(a).x > 1 && w.linearVelocity(ground) == .zero)
        var found = 0
        w.query(AABB(lower: Vec2(-0.4, 0.2), upper: Vec2(-0.2, 0.4))) { _ in found += 1; return true }
        #expect(found == 1)
    }

    // MARK: Trace

    @Test func traceShowsEveryPhase() throws {
        let (w, _) = worldWithGround()
        addBox(w, Vec2(0, 0.5))
        w.substeps = 2
        run(w, seconds: 0.1)
        let trace = StepTrace()
        w.step(dt, trace: trace)
        #expect(trace.frames.map(\.phase) == [
            .start, .broadPhase, .narrowPhase,
            .integrateVelocities(substep: 0), .warmStart(substep: 0), .solve(substep: 0), .integratePositions(substep: 0), .relax(substep: 0),
            .integrateVelocities(substep: 1), .warmStart(substep: 1), .solve(substep: 1), .integratePositions(substep: 1), .relax(substep: 1),
            .restitution, .finalize])
        for f in trace.frames { #expect(!f.phase.title.isEmpty && !f.phase.explanation.isEmpty && f.bodies.count == 2) }
        // At rest, the impulses hold the box up: Σ impulse = m·g·h.
        let m = try #require(trace.frames.last?.contacts.first).manifold
        #expect(abs(m.p0.normalImpulse + m.p1.normalImpulse - g * dt / 2) < 1e-3)
    }

    @Test func tracingDoesNotChangeTheResult() {
        func height(_ trace: Bool) -> Float {
            let (w, _) = worldWithGround()
            var b = addBox(w, Vec2(0, 1), angle: 0.3)
            b = addBox(w, Vec2(0.2, 2.2), angle: 0.1)
            for _ in 0..<60 { w.step(dt, trace: trace ? StepTrace() : nil) }
            return w.transform(b).p.y
        }
        #expect(height(true) == height(false))
    }
}

struct ImpactAndStiffnessTests {
    /// A blow must travel through a stack within the step, not come back as bounce.
    @Test func droppedStackDoesNotBounce() {
        let w = World()
        let ground = w.addBody(BodyDef(type: .fixed))
        w.addShape(ground, .box(width: 40, height: 1, center: Vec2(0, -0.5)))
        var top = ground
        for i in 0..<5 {
            top = w.addBody(BodyDef(position: Vec2(0, 5.5 + Float(i))))
            w.addShape(top, .box(width: 1, height: 1))
        }
        var rebound: Float = 0
        for _ in 0..<240 { w.step(1 / 60); rebound = max(rebound, w.linearVelocity(top).y) }
        // It lands at about 10 m/s.
        #expect(rebound < 1)
        #expect(abs(w.center(top).y - 4.5) < 0.05)
    }

    /// More substeps must buy stiffer joints: the sag of a welded cantilever falls.
    @Test func substepsStiffenJoints() {
        func sag(_ substeps: Int) -> Float {
            let w = World(); w.substeps = substeps; w.allowSleep = false
            var last = w.addBody(BodyDef(type: .fixed))
            for i in 0..<8 {
                var d = BodyDef(position: Vec2(0.25 + 0.5 * Float(i), 0)); d.linearDamping = 1
                let b = w.addBody(d)
                w.addShape(b, .box(width: 0.5, height: 0.2))
                w.addJoint(.weld(w, last, b, at: Vec2(0.5 * Float(i), 0)))
                last = b
            }
            for _ in 0..<1200 { w.step(1 / 60) }
            return -w.center(last).y
        }
        let coarse = sag(4), fine = sag(8)
        #expect(coarse > 0 && fine > 0 && fine < 0.4 * coarse)
    }
}
