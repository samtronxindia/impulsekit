import Testing
@testable import ImpulseKit

/// Saving a world and restoring it. The test for "the same" is strict: two worlds are the same when
/// their snapshots have the same bytes, which covers every number that one step leaves for the next.
struct SnapshotTests {
    let dt: Float = 1 / 60

    /// A bit of everything: a falling pile, each kind of joint, assemblies, a sensor, removed
    /// things, water, a plane, a rocket, a spinning ball.
    private func makeBusyWorld() -> World {
        let w = World()
        let ground = w.addBody(BodyDef(type: .fixed))
        w.addShape(ground, .box(width: 60, height: 1, center: Vec2(0, -0.5)))
        for row in 0..<6 {
            for column in 0..<4 {
                let b = w.addBody(BodyDef(position: Vec2(-12 + Float(column) * 1.05, 0.7 + Float(row) * 1.1), angle: 0.05 * Float(row)))
                w.addShape(b, column % 2 == 0 ? .box(width: 1, height: 0.9) : .circle(radius: 0.45), ShapeDef(restitution: 0.3))
            }
        }
        func disk(_ p: Vec2) -> BodyID { let b = w.addBody(BodyDef(position: p)); w.addShape(b, .circle(radius: 0.2)); return b }
        let hub = disk(Vec2(0, 6))
        w.addJoint(.hinge(w, ground, hub, at: Vec2(0, 6)))
        w.addJoint(.rod(w, hub, disk(Vec2(1, 6)), from: Vec2(0, 6), to: Vec2(1, 6)))
        w.addJoint(.spring(w, hub, disk(Vec2(-1, 6)), from: Vec2(0, 6), to: Vec2(-1, 6), hertz: 2, dampingRatio: 0.1))
        w.addJoint(.string(w, hub, disk(Vec2(0, 7)), from: Vec2(0, 6), to: Vec2(0, 7)))
        w.addJoint(.weld(w, hub, disk(Vec2(0.5, 5.5)), at: Vec2(0.2, 5.8)))
        w.addJoint(.slider(w, ground, disk(Vec2(3, 5)), at: Vec2(3, 5), axis: Vec2(1, 0.3)))
        w.addJoint(.drag(w, ground: ground, disk(Vec2(4, 7)), at: Vec2(4, 7), maxForce: 50))
        var weak = JointDef.rod(w, ground, disk(Vec2(5, 8)), from: Vec2(5, 9), to: Vec2(5, 8))
        weak.breakForce = 0.5                                  // it breaks when the disk starts to hang on it
        w.addJoint(weak)
        _ = w.addRope(from: Vec2(-4, 9), to: Vec2(-1, 9), segments: 8, anchorA: ground)
        _ = w.addRagdoll(at: Vec2(-6, 4))
        let car = w.addCar(at: Vec2(6, 0.8))
        car.drive(w, throttle: 0.7)

        var sensor = ShapeDef(); sensor.isSensor = true
        w.addShape(ground, .box(width: 3, height: 3, center: Vec2(-10, 2)), sensor)
        var bullet = BodyDef(position: Vec2(-25, 2)); bullet.isBullet = true; bullet.linearVelocity = Vec2(80, 0)
        w.addShape(w.addBody(bullet), .circle(radius: 0.1), ShapeDef(density: 20))
        let platform = w.addBody(BodyDef(type: .kinematic, position: Vec2(-18, 1)))
        w.addShape(platform, .box(width: 2, height: 0.2))
        w.setLinearVelocity(platform, Vec2(0.5, 0))

        // Holes in every list.
        let gone = [disk(Vec2(20, 3)), disk(Vec2(21, 3)), disk(Vec2(22, 3))]
        w.addJoint(.rod(w, gone[0], gone[2], from: Vec2(20, 3), to: Vec2(22, 3)))
        w.removeBody(gone[1]); w.removeBody(gone[0])

        for (a, b) in [(Vec2(12, 0), Vec2(12, 3)), (Vec2(15, 0), Vec2(15, 3))] { w.addShape(ground, .segment(from: a, to: b)) }
        w.fluid.config.spacing = 0.15
        w.fluid.fill(AABB(lower: Vec2(12, 0), upper: Vec2(15, 1.2)), tag: 3)
        w.addShape(w.addBody(BodyDef(position: Vec2(13.5, 2))), .box(width: 0.6, height: 0.6), ShapeDef(density: 0.4))

        w.flight.air = Air(density: 1.225, scaleHeight: 8500, wind: Vec2(1, 0))
        w.flight.planets = [Flight.Planet(center: Vec2(500, 500), radius: 20, surfaceGravity: 3)]
        var planeDef = BodyDef(position: Vec2(0, 60)); planeDef.linearVelocity = Vec2(30, 0)
        let plane = w.addBody(planeDef)
        w.addShape(plane, .box(width: 6, height: 0.6), ShapeDef(density: 200))
        w.flight.addWing(plane, Flight.Wing(position: Vec2(0.2, 0), angle: 0.05, area: 14))
        w.flight.setDeflection(w.flight.addWing(plane, Flight.Wing(position: Vec2(-3, 0), area: 3)), -0.05)
        w.flight.setThrottle(w.flight.addPropeller(plane, Flight.Propeller(position: Vec2(3, 0), staticThrust: 2500, topSpeed: 70)), 0.7)
        let rocket = w.addBody(BodyDef(position: Vec2(25, 3)))
        w.addShape(rocket, .box(width: 0.5, height: 2), ShapeDef(density: 50))
        let engine = w.flight.addThruster(rocket, Flight.Thruster(position: Vec2(0, -1), maxThrust: 2000, exhaustSpeed: 80, maxGimbal: 0.1))
        w.flight.setFuel(rocket, 30, at: Vec2(0, -0.5)); w.flight.setThrottle(engine, 1); w.flight.setGimbal(engine, 0.01)
        let ball = disk(Vec2(-28, 5))
        w.setLinearVelocity(ball, Vec2(10, 15)); w.setAngularVelocity(ball, 60)
        w.flight.setDrag(ball, area: 0.05); w.flight.setSpinLift(ball, radius: 0.2)
        return w
    }

    /// At many moments, because what matters differs: the first impact, sloshing, sleep.
    @Test func restoredWorldGoesOnExactly() {
        let w = makeBusyWorld()
        var broke = 0
        for round in 0..<12 {
            let saved = w.snapshot(), other = World()
            other.restore(saved)
            #expect(other.snapshot() == saved, "round \(round): not even the copy is the same")
            for _ in 0..<40 { w.step(dt); broke += w.brokenJoints.count; other.step(dt) }
            #expect(other.snapshot() == w.snapshot(), "round \(round): the copy drifted away")
        }
        #expect(broke == 1)
    }

    /// Back in the same world, which has moved on, gained and lost things.
    @Test func rewind() {
        let w = makeBusyWorld()
        for _ in 0..<30 { w.step(dt) }
        let body = w.addBody(BodyDef(position: Vec2(8, 5)))
        let shape = w.addShape(body, .circle(radius: 0.3))
        w.step(dt)
        let saved = w.snapshot(), at = w.transform(body).p
        for _ in 0..<60 { w.step(dt) }
        let after = w.snapshot()

        w.restore(saved)
        w.removeBody(body)
        w.gravity = Vec2(3, 0); w.allowSleep = false; w.substeps = 2
        w.flight.air = .vacuum; w.flight.planets = []
        w.fluid.removeAll()
        let late = w.addBody(BodyDef(position: Vec2(0, 30)))
        for _ in 0..<50 { w.addShape(late, .circle(radius: 0.1)) }
        for _ in 0..<20 { w.step(dt) }

        w.restore(saved)
        #expect(w.snapshot() == saved)
        #expect(w.isValid(body) && w.isValid(shape) && w.transform(body).p == at)
        #expect(w.gravity == Vec2(0, -9.81) && w.allowSleep && w.substeps == 4)
        for _ in 0..<60 { w.step(dt) }
        #expect(w.snapshot() == after)
    }

    /// Things added to a restored world get the same slots, and it can be edited like any other.
    @Test func editsAfterARestore() {
        let w = makeBusyWorld()
        for _ in 0..<50 { w.step(dt) }
        let other = World()
        other.restore(w.snapshot())
        for world in [w, other] {
            let b = world.addBody(BodyDef(position: Vec2(-10, 9)))
            world.addShape(b, .box(width: 1, height: 1))
            world.explode(at: Vec2(-10, 1), radius: 4, impulsePerMeter: 5)
            world.addRagdoll(at: Vec2(2, 3))
            // Flight's handles count up, and the count has to go on where it was.
            world.flight.addWing(b, Flight.Wing(area: 1))
            world.flight.setThrottle(world.flight.addThruster(b, Flight.Thruster(maxThrust: 5)), 1)
            if let hit = world.body(at: Vec2(-11, 0.6), radius: 1) { world.removeBody(hit) }
            for _ in 0..<60 { world.step(dt) }
        }
        #expect(w.snapshot() == other.snapshot())
    }

    @Test func sleepIsSaved() {
        let w = World()
        let ground = w.addBody(BodyDef(type: .fixed))
        w.addShape(ground, .box(width: 10, height: 1, center: Vec2(0, -0.5)))
        let box = w.addBody(BodyDef(position: Vec2(0, 0.5)))
        w.addShape(box, .box(width: 1, height: 1))
        for _ in 0..<120 { w.step(dt) }
        #expect(!w.isAwake(box))
        let other = World()
        other.gravity = Vec2(0, -1)
        other.restore(w.snapshot())
        #expect(!other.isAwake(box))
        other.wake(box)
        #expect(other.isAwake(box))
    }

    @Test func calmWaterIsSaved() {
        let w = World()
        let tank = w.addBody(BodyDef(type: .fixed))
        for (a, b) in [(Vec2(0, 0), Vec2(2, 0)), (Vec2(0, 2), Vec2(0, 0)), (Vec2(2, 0), Vec2(2, 2))] { w.addShape(tank, .segment(from: a, to: b)) }
        w.fluid.fill(AABB(lower: Vec2(0, 0), upper: Vec2(2, 0.8)))
        for _ in 0..<1200 where !w.fluid.isAsleep { w.step(dt) }
        #expect(w.fluid.isAsleep)
        let other = World()
        other.restore(w.snapshot())
        #expect(other.fluid.isAsleep && other.fluid.pressure(0) == w.fluid.pressure(0))
        for _ in 0..<10 { other.step(dt) }
        #expect(other.fluid.isAsleep)
    }

    /// A lone fast drop above a pool. That it flies alone is known from the step before, and it
    /// decides how finely the next step is cut.
    @Test func loneDropsAreSaved() {
        let w = World()
        let tank = w.addBody(BodyDef(type: .fixed))
        for (a, b) in [(Vec2(0, 0), Vec2(2, 0)), (Vec2(0, 2), Vec2(0, 0)), (Vec2(2, 0), Vec2(2, 2))] { w.addShape(tank, .segment(from: a, to: b)) }
        w.fluid.fill(AABB(lower: Vec2(0, 0), upper: Vec2(2, 0.5)))
        w.fluid.addParticle(at: Vec2(1, 30), velocity: Vec2(0, -20))
        for _ in 0..<5 { w.step(dt) }
        let other = World()
        other.restore(w.snapshot())
        for _ in 0..<5 { w.step(dt); other.step(dt) }
        #expect(other.snapshot() == w.snapshot())
    }

    @Test func bytesGoThereAndBack() throws {
        let w = makeBusyWorld()
        for _ in 0..<20 { w.step(dt) }
        let saved = w.snapshot()
        let read = try #require(WorldSnapshot(bytes: saved.bytes))
        #expect(read == saved)
        #expect(WorldSnapshot(bytes: World().snapshot().bytes) != nil)
    }

    @Test func badBytesAreTurnedAway() {
        let w = makeBusyWorld()
        w.step(dt)
        let good = w.snapshot().bytes
        #expect(WorldSnapshot(bytes: []) == nil)
        #expect(WorldSnapshot(bytes: Array("not a world, but long enough".utf8)) == nil)
        #expect(WorldSnapshot(bytes: good.dropLast()) == nil)
        for at in [0, 4, 8, 16, good.count / 2, good.count - 1] {
            var bad = good
            bad[at] ^= 0x10
            #expect(WorldSnapshot(bytes: bad) == nil, "byte \(at)")
        }
        // Behind the checksum: bytes that stop early, go on too long, or are noise.
        let state = w.snapshot().state
        for length in stride(from: 0, to: state.count, by: max(1, state.count / 40)) { #expect(!World().load(Array(state[0..<length]))) }
        #expect(!World().load(state + [0]))
        #expect(!World().load([UInt8](repeating: 0xFF, count: 5000)))
    }

    /// A new property must be added to its list in `SavedFields.swift`, and the format raised.
    @Test func everyFieldIsListed() {
        func check<T: Saved>(_ x: T) {
            let coder = SaveCoder()
            var copy = x
            copy.save(coder)
            #expect(coder.fields == Mirror(reflecting: x).children.count, "\(T.self)")
        }
        check(Body()); check(Shape()); check(ConvexShape()); check(Filter())
        check(Contact()); check(Manifold()); check(ManifoldPoint()); check(ContactEvent.blank)
        check(Joint()); check(Gains.rigid)
        check(BroadPhase.Node(box: AABB(lower: .zero, upper: .zero)))
        check(ParticleFluid.Config()); check(FluidWalls.Memory())
        check(Air()); check(Flight.Planet(radius: 1)); check(DragStore.Entry.blank)
        check(WingStore.Entry.blank); check(Flight.Wing()); check(Flight.Airfoil()); check(Flight.WingState())
        check(PropellerEntry.blank); check(PropellerEntry.blank.propeller)
        check(ThrusterStore.Entry.blank); check(ThrusterStore.Entry.blank.thruster)
        // For these, someone has to decide: does the new property outlive a step? Then save it. Then correct the number.
        #expect(Mirror(reflecting: World()).children.count == 31)
        #expect(Mirror(reflecting: Flight()).children.count == 8)
        #expect(Mirror(reflecting: ParticleFluid()).children.count == 28)
        #expect(Mirror(reflecting: FluidWalls()).children.count == 14)
        #expect(Mirror(reflecting: BroadPhase()).children.count == 4)
        #expect(Mirror(reflecting: ContactStore()).children.count == 4)
        #expect(Mirror(reflecting: WingStore()).children.count == 3)
        #expect(Mirror(reflecting: ThrusterStore()).children.count == 2)
        #expect(Mirror(reflecting: DragStore()).children.count == 1)
    }
}
