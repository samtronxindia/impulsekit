import Testing
@testable import ImpulseKit

struct FluidTests {
    /// An open tank of three lines without thickness.
    private func tank(width: Float, height: Float, spacing: Float) -> World {
        let w = World()
        let walls = w.addBody(BodyDef(type: .fixed))
        w.addShape(walls, .segment(from: .zero, to: Vec2(width, 0)))
        w.addShape(walls, .segment(from: Vec2(0, height), to: .zero))
        w.addShape(walls, .segment(from: Vec2(width, 0), to: Vec2(width, height)))
        w.fluid.config.spacing = spacing
        return w
    }
    private func run(_ w: World, _ steps: Int) { for _ in 0..<steps { w.step(1.0 / 60) } }
    private func rmsSpeed(_ f: ParticleFluid) -> Float {
        (f.velocities.reduce(0) { $0 + $1.lengthSquared } / Float(max(1, f.count))).squareRoot()
    }
    private var allFinite: (ParticleFluid) -> Bool {
        { $0.positions.allSatisfy { $0.x.isFinite && $0.y.isFinite } && $0.velocities.allSatisfy { $0.x.isFinite && $0.y.isFinite } }
    }

    @Test func fillHasRestDensity() {
        let f = World().fluid
        f.config.spacing = 0.1
        let added = f.fill(AABB(lower: .zero, upper: Vec2(3, 2)), tag: 7)
        #expect(added == f.count)
        #expect(abs(Float(added) - 600) < 20)
        #expect(f.tags.allSatisfy { $0 == 7 })
        f.config.maxParticles = added + 5
        #expect(f.fill(AABB(lower: .zero, upper: Vec2(3, 2))) == 5)
        f.removeOutside(AABB(lower: .zero, upper: Vec2(1.5, 2)))
        #expect(f.positions.allSatisfy { $0.x <= 1.5 } && f.count > 250)
        f.removeAll()
        #expect(f.count == 0)
    }

    /// 40 layers of particles. The deepest water must be as dense as the rest.
    @Test func deepColumnDoesNotCompress() {
        let w = tank(width: 0.5, height: 3, spacing: 0.05)
        w.fluid.fill(AABB(lower: .zero, upper: Vec2(0.5, 2)))
        run(w, 300)
        let f = w.fluid
        // Count in a band near the bottom against rest density: 1 per spacing². Whole rows would make the count jump,
        // so weigh each particle by how much of its own cell lies within the band.
        let low: Float = 0.1, high: Float = 0.6, s: Float = 0.05
        let inBand = f.positions.reduce(Float(0)) { $0 + max(0, min(1, (min(high, $1.y + s / 2) - max(low, $1.y - s / 2)) / s)) }
        let expected = (high - low) * 0.5 / (s * s)
        #expect(abs(inBand / expected - 1) < 0.05, "\(inBand) particles, not \(expected)")
        #expect((0..<f.count).allSatisfy { f.error[$0] < 0.05 })
        // Surface where the volume says it is.
        let top = f.positions.map(\.y).max()!
        #expect(abs(top - (Float(f.count) * s * s / 0.5 - s / 2)) < 0.08)
    }

    /// p = ρ g d.
    @Test func hydrostaticPressure() {
        let w = tank(width: 1, height: 3, spacing: 0.05)
        w.fluid.config.density = 3
        w.fluid.fill(AABB(lower: .zero, upper: Vec2(1, 1.5)))
        run(w, 400)
        let surface = w.fluid.positions.map(\.y).max()! + 0.025
        for depth: Float in [0.4, 0.8, 1.2] {
            var sum: Float = 0, n: Float = 0
            for (i, p) in w.fluid.positions.enumerated() where abs(surface - p.y - depth) < 0.1 { sum += w.fluid.pressure(i); n += 1 }
            let expected = 3 * 9.81 * depth
            #expect(abs(sum / n / expected - 1) < 0.1, "\(sum / n) N/m at \(depth) m, not \(expected)")
        }
    }

    /// Round and heavy: the wedges between it and the floor must not swallow water or stir it for ever.
    @Test func waterAroundASunkenBodyComesToRest() {
        let w = tank(width: 2, height: 5, spacing: 0.06)
        w.fluid.fill(AABB(lower: .zero, upper: Vec2(2, 0.8)))
        let bar = w.addBody(BodyDef(position: Vec2(1, 1)))
        w.addShape(bar, .capsule(from: Vec2(-0.1, 0), to: Vec2(0.1, 0), radius: 0.06), ShapeDef(density: 3))
        run(w, 900)
        #expect(w.fluid.isAsleep)
        #expect((0..<w.fluid.count).allSatisfy { w.fluid.error[$0] < 0.1 })
    }

    @Test func veryLightBodyFloatsCalmly() {
        let w = tank(width: 2, height: 9, spacing: 0.06)
        w.fluid.fill(AABB(lower: .zero, upper: Vec2(2, 0.8)))
        let cork = w.addBody(BodyDef(position: Vec2(1, 0.3)))
        w.addShape(cork, .circle(radius: 0.15), ShapeDef(density: 0.03))
        var top: Float = 0
        for _ in 0..<600 { w.step(1.0 / 60); top = max(top, w.center(cork).y) }
        #expect(top < 1.8, "jumped to \(top)")
        #expect(abs(w.center(cork).y - 0.95) < 0.1)
        #expect(w.linearVelocity(cork).length < 0.1)
    }

    @Test func comesToRestWithFlatSurface() {
        let w = tank(width: 2, height: 6, spacing: 0.1)
        w.fluid.fill(AABB(lower: .zero, upper: Vec2(1, 1.6)))
        run(w, 1500)
        #expect(w.fluid.isAsleep)
        var tops = [Float](repeating: 0, count: 8)
        for p in w.fluid.positions { let c = max(0, min(7, Int(p.x * 4))); tops[c] = max(tops[c], p.y) }
        #expect(tops.max()! - tops.min()! < 0.11, "\(tops)")
        // Asleep means free, but a poke wakes it.
        let before = w.fluid.positions[0]
        run(w, 10)
        #expect(w.fluid.positions[0] == before)
        w.fluid.applyRadialImpulse(at: Vec2(1, 0.8), radius: 0.5, strength: 3)
        #expect(!w.fluid.isAsleep)
        run(w, 5)
        #expect(rmsSpeed(w.fluid) > 0.1)
    }

    @Test func momentumIsConservedInFreeSpace() {
        let w = World()
        w.gravity = .zero
        w.fluid.config.spacing = 0.05
        w.fluid.config.viscosity = 0.3
        w.fluid.config.surfaceTension = 0.5
        w.fluid.fill(AABB(lower: Vec2(-1, 0), upper: Vec2(-0.4, 0.6)), velocity: Vec2(3, 0.5))
        w.fluid.fill(AABB(lower: Vec2(0.4, 0.2), upper: Vec2(1, 0.8)), velocity: Vec2(-2, 0))
        let box = w.addBody(BodyDef(position: Vec2(0, 0.4)))
        w.addShape(box, .box(width: 0.3, height: 0.3), ShapeDef(density: 0.7))
        let m = w.fluid.config.density * 0.05 * 0.05
        func momentum() -> Vec2 {
            // The last push on the box is still waiting as a force.
            w.fluid.velocities.reduce(.zero) { $0 + m * $1 } + w.mass(box) * w.linearVelocity(box) + w.bodies[box.index].force / 60
        }
        let before = momentum(), count = w.fluid.count
        run(w, 120)
        #expect((momentum() - before).length < 1e-4)
        #expect(w.linearVelocity(box).length > 0.05)
        #expect(w.fluid.count == count)
    }

    @Test(arguments: [Float(0.3), 0.5, 0.8]) func floatsAsArchimedesSaid(density: Float) {
        let w = tank(width: 2, height: 5, spacing: 0.06)
        w.fluid.fill(AABB(lower: .zero, upper: Vec2(2, 0.8)))
        // Wide and low, so that it floats flat.
        let size = Vec2(0.8, 0.4)
        let box = w.addBody(BodyDef(position: Vec2(1, 1.1)))
        w.addShape(box, .box(width: size.x, height: size.y), ShapeDef(density: density))
        run(w, 500)
        // Water level from the volumes of water and submerged box.
        let water = Float(w.fluid.count) * 0.06 * 0.06
        let level = (water + density * size.x * size.y) / 2
        let submerged = (level - (w.center(box).y - size.y / 2)) / size.y
        #expect(abs(submerged - density) < 0.15 * density, "\(submerged) under water, not \(density)")
        #expect(w.linearVelocity(box).length < 0.1)
    }

    @Test func denseBodySinksAndLightOneIsNotPushedThrough() {
        let w = tank(width: 2, height: 5, spacing: 0.08)
        w.fluid.fill(AABB(lower: .zero, upper: Vec2(2, 1)))
        let iron = w.addBody(BodyDef(position: Vec2(0.6, 1.5))), cork = w.addBody(BodyDef(position: Vec2(1.4, 1.5)))
        w.addShape(iron, .circle(radius: 0.15), ShapeDef(density: 5))
        w.addShape(cork, .circle(radius: 0.15), ShapeDef(density: 0.1))
        run(w, 500)
        #expect(w.center(iron).y < 0.2)
        #expect(w.center(cork).y > 1)
    }

    /// The front of an endless reservoir without friction runs at 2√(gH) (Ritter 1892). A short column of height H takes
    /// time to get going and stays below that, but the scale √(gH) is the same for every size.
    @Test func damBreakFront() {
        func speed(_ h: Float) -> Float {
            let w = tank(width: 12, height: 6, spacing: h / 20)
            w.fluid.fill(AABB(lower: .zero, upper: Vec2(h / 2, h)))
            func front() -> Float { w.fluid.positions.map(\.x).max()! }
            // Times scale with √(H/g).
            let steps = Int(60 * (h / 9.81).squareRoot())
            run(w, steps)
            let a = front()
            run(w, steps)
            return (front() - a) / (Float(steps) / 60) / (9.81 * h).squareRoot()
        }
        let small = speed(0.75), large = speed(3)
        #expect(small > 1.1 && small < 2, "\(small) √(gH)")
        #expect(abs(small / large - 1) < 0.15, "\(small) and \(large) √(gH)")
    }

    @Test func nothingLeaksFromAShakenBox() {
        let w = World()
        w.fluid.config.spacing = 0.06
        let box = w.addBody(BodyDef(type: .kinematic))
        let c = [Vec2(-1, -1), Vec2(1, -1), Vec2(1, 1), Vec2(-1, 1)]
        for i in 0..<4 { w.addShape(box, .segment(from: c[i], to: c[(i + 1) % 4])) }
        w.fluid.fill(AABB(lower: Vec2(-0.95, -0.95), upper: Vec2(0.95, 0)))
        let ball = w.addBody(BodyDef(position: Vec2(0, 0.5)))
        w.addShape(ball, .circle(radius: 0.2), ShapeDef(density: 5))
        let n = w.fluid.count
        for k in 0..<160 {
            w.setAngularVelocity(box, k / 60 % 2 == 0 ? 3 : -3)
            w.setLinearVelocity(box, Vec2(k / 20 % 2 == 0 ? 5 : -5, 0))
            if k % 80 == 40 { w.fluid.applyRadialImpulse(at: w.center(box), radius: 1, strength: 30) }
            w.step(1.0 / 60)
        }
        let xf = w.transform(box)
        #expect(w.fluid.count == n)
        #expect(w.fluid.positions.allSatisfy { let p = xf.unapply($0); return abs(p.x) <= 1 && abs(p.y) <= 1 })
    }

    @Test func sameInputSameBits() {
        func simulate(threads: Bool) -> [Vec2] {
            let w = tank(width: 2, height: 4, spacing: 0.04)
            w.multithreaded = threads
            w.fluid.fill(AABB(lower: .zero, upper: Vec2(1.2, 1.6)))
            w.addShape(w.addBody(BodyDef(position: Vec2(1.5, 0.3))), .box(width: 0.3, height: 0.3), ShapeDef(density: 0.4))
            run(w, 45)
            return Array(w.fluid.positions)
        }
        let one = simulate(threads: false)
        #expect(one == simulate(threads: false))
        #expect(one == simulate(threads: true))
    }

    @Test func oddInputIsHarmless() {
        let w = tank(width: 3, height: 3, spacing: 0.1), f = w.fluid
        f.addParticle(at: Vec2(.nan, 0))
        f.addParticle(at: Vec2(0, .infinity))
        #expect(f.count == 0)
        w.step(1.0 / 60)
        for _ in 0..<100 { f.addParticle(at: Vec2(1, 1)) }
        f.addParticle(at: Vec2(1e30, -1e30))
        f.addParticle(at: Vec2(2, 1), velocity: Vec2(1e20, 0))
        run(w, 60)
        #expect(allFinite(f))
        // The clump swells and does not explode.
        #expect(f.positions.filter { abs($0.x) < 10 }.allSatisfy { $0.y < 4 })
        f.config.spacing = -1; f.config.viscosity = .nan; f.config.density = 0
        run(w, 5)
        w.step(0); w.step(0.2)
        #expect(allFinite(f))
        #expect(f.count == 102)
    }

    @Test func spacingMayChangeWhileRunning() {
        let w = tank(width: 2, height: 8, spacing: 0.06), f = w.fluid
        f.fill(AABB(lower: .zero, upper: Vec2(2, 0.8)))
        run(w, 60)
        f.config.spacing = 0.1
        run(w, 300)
        // Same particles, (0.1 / 0.06)² times the area.
        let middle = f.positions.reduce(0) { $0 + $1.y } / Float(f.count)
        #expect(abs(middle - 0.5 * Float(f.count) * 0.01 / 2) < 0.1, "\(middle)")
        #expect(f.positions.allSatisfy { $0.x >= 0 && $0.x <= 2 && $0.y >= 0 && $0.y < 5 })
    }

    @Test func honeyIsSlowerThanWater() {
        func front(_ viscosity: Float) -> Float {
            let w = tank(width: 4, height: 4, spacing: 0.08)
            w.fluid.config.viscosity = viscosity
            w.fluid.fill(AABB(lower: .zero, upper: Vec2(0.8, 1.6)))
            run(w, 45)
            return w.fluid.positions.map(\.x).max()!
        }
        let water = front(0), syrup = front(0.6), honey = front(1)
        #expect(water > syrup + 0.2 && syrup > honey + 0.2, "\(water) \(syrup) \(honey)")
    }

    /// A box squeezed between water and a wall gives way in no direction. The water must notice.
    @Test func blockedBodyDoesNotCrushWater() {
        let w = tank(width: 3, height: 5, spacing: 0.06)
        w.fluid.fill(AABB(lower: .zero, upper: Vec2(1.2, 1.8)))
        w.addShape(w.addBody(BodyDef(position: Vec2(2.75, 0.2))), .box(width: 0.4, height: 0.4), ShapeDef(density: 0.4))
        run(w, 180)
        let crushed = (0..<w.fluid.count).filter { w.fluid.error[$0] > 0.3 }.count
        #expect(crushed < w.fluid.count / 100, "\(crushed) crushed")
    }

    @Test func floatingSceneFallsAsleepAndWakes() {
        let w = tank(width: 2, height: 5, spacing: 0.1)
        w.fluid.fill(AABB(lower: .zero, upper: Vec2(2, 1)))
        let box = w.addBody(BodyDef(position: Vec2(1, 1.1)))
        w.addShape(box, .box(width: 0.6, height: 0.3), ShapeDef(density: 0.5))
        run(w, 1500)
        #expect(!w.isAwake(box))
        #expect(w.fluid.isAsleep)
        let y = w.center(box).y
        // Pull the plug: without water the box must fall.
        w.fluid.removeOutside(AABB(lower: .zero, upper: Vec2(0.3, 5)))
        run(w, 120)
        #expect(w.center(box).y < y - 0.3)
    }

    @Test func dragCarriesWaterAlong() {
        let w = tank(width: 3, height: 3, spacing: 0.1)
        w.fluid.fill(AABB(lower: .zero, upper: Vec2(3, 1)))
        w.fluid.drag(at: Vec2(1.5, 0.5), radius: 0.4, velocity: Vec2(2, 0))
        #expect(w.fluid.velocities.contains { $0.x > 1 })
        #expect(w.fluid.velocities.allSatisfy { $0.x <= 2 })
    }
}
