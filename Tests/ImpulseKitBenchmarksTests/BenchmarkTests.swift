import Testing
import ImpulseKit
@testable import ImpulseKitBenchmarks

// A benchmark is only worth reading if its scenes do what their names say. These tests check that
// each scene holds what it claims and still behaves after a few seconds, and that the runner and
// the report add up. They do not check speed: that depends on the machine.

/// Steps a world at 60 Hz.
private func run(_ world: World, seconds: Float) {
    for _ in 0..<Int((seconds * 60).rounded()) { world.step(1 / 60) }
}

/// Where the dynamic bodies are, one point per shape.
private func dynamicPositions(_ world: World) -> [Vec2] {
    var points: [Vec2] = []
    world.forEachShape { if $0.bodyType == .dynamic { points.append($0.transform.p) } }
    return points
}

@Suite struct BenchmarkSceneTests {
    @Test func everySceneHoldsWhatItSays() {
        func counts(_ scene: BenchmarkScene) -> StepStats {
            let world = scene.makeWorld()
            world.step(1 / 60)                              // the counts are those of the last step
            #expect(!world.allowSleep)
            return world.stats
        }
        #expect(counts(.pyramid).bodies == 300 + 1)        // and the ground
        #expect(counts(.tumbler).bodies == 300 + 1)        // and the drum
        #expect(counts(.bigTumbler).bodies == 1000 + 1)
        let liquid = counts(.liquid)
        #expect(liquid.bodies == 100 + 2)                  // and the tank and the paddle wheel
        #expect((1900...2100).contains(liquid.particles))
        let dolls = counts(.ragdolls)
        #expect(dolls.bodies == 300 + 1)
        #expect(dolls.joints == 270)
    }

    /// The three settings the benchmark times. 2 substeps at 120 Hz must hold the pile as 4 at 60 Hz do.
    @Test(arguments: [[60, 4], [120, 4], [120, 2]])
    func pyramidStaysUp(setting: [Int]) {
        let hertz = setting[0]
        let world = BenchmarkScene.pyramid.makeWorld()
        world.substeps = setting[1]
        for _ in 0..<3 * hertz { world.step(1 / Float(hertz)) }       // 3 seconds
        let points = dynamicPositions(world)
        let top = points.map(\.y).max() ?? 0
        // 24 rows of half-meter boxes: the top one sits 11.75 m up.
        #expect(abs(top - 11.75) < 0.15)
        #expect(points.allSatisfy { $0.y > 0.2 && abs($0.x) < 6.1 })
        #expect(world.stats.awakeBodies == 300)             // sleeping is off, so all of them are solved
    }

    @Test(arguments: [BenchmarkScene.tumbler, .bigTumbler])
    func nothingLeavesTheDrum(scene: BenchmarkScene) {
        let world = scene.makeWorld()
        run(world, seconds: scene == .tumbler ? 4 : 1.5)
        let count: Float = scene == .tumbler ? 300 : 1000
        let half = 0.5 * (0.4 * count).squareRoot()
        // The drum is a square, so its corners are √2 half sides from the middle.
        let reach = half * Float(2).squareRoot() + 0.1
        let points = dynamicPositions(world)
        #expect(points.count == Int(count))
        #expect(points.allSatisfy { $0.x.isFinite && $0.y.isFinite && $0.length < reach })
        #expect(world.kineticEnergy() > 0)                  // still moving
    }

    @Test func liquidAndBodiesStayInTheTankAndKeepMoving() {
        let world = BenchmarkScene.liquid.makeWorld()
        let before = world.fluid.count
        run(world, seconds: 6)
        let tank = AABB(lower: Vec2(-0.2, -0.2), upper: Vec2(10.2, 13))
        #expect(world.fluid.count == before)
        #expect(world.fluid.positions.allSatisfy { tank.contains($0) })
        #expect(dynamicPositions(world).allSatisfy { tank.contains($0) })
        #expect(dynamicPositions(world).count == 100)
        // The paddle wheel is still stirring: the liquid and the bodies have not come to rest.
        let speeds = world.fluid.velocities.map(\.length)
        #expect(speeds.reduce(0, +) / Float(speeds.count) > 0.2)
        #expect(world.kineticEnergy() > 1)
        #expect(!world.fluid.isAsleep)
    }

    @Test func ragdollsLandBetweenTheWalls() {
        let world = BenchmarkScene.ragdolls.makeWorld()
        run(world, seconds: 4)
        let points = dynamicPositions(world)
        #expect(points.count == 300)
        #expect(points.allSatisfy { abs($0.x) < 9.6 && $0.y > 0 && $0.y < 8 })
        #expect(world.stats.joints == 270)                  // no hinge has broken
    }
}

@Suite struct BenchmarkRunnerTests {
    @Test func aRunTimesEveryStep() {
        let result = Benchmark.run(BenchmarkRun(scene: .pyramid, hertz: 60, substeps: 4), warmUp: 0.1, seconds: 0.5)
        #expect(result.steps == 30)
        #expect(result.mean.total > 0)
        #expect(result.worst >= result.mean.total)
        // The phases are all of a step, so they add up to its total.
        let parts = result.mean.broadPhase + result.mean.narrowPhase + result.mean.solver + result.mean.continuous + result.mean.fluid
        #expect(abs(parts - result.mean.total) < 1e-6 * max(1, result.mean.total))
        #expect(result.mean.touchingContacts > 300)
        #expect(result.mean.fluid == 0 || result.mean.particles == 0)
        #expect(abs(result.frameShare - result.mean.total / (1000.0 / 60)) < 1e-12)
    }

    @Test func rateAndSubstepsAreUsed() {
        let run = BenchmarkRun(scene: .ragdolls, hertz: 120, substeps: 2)
        #expect(run.label == "120 Hz, 2 substeps")
        #expect(abs(run.frameMilliseconds - 8.3333) < 0.001)
        let result = Benchmark.run(run, multithreaded: false, warmUp: 0, seconds: 0.25)
        #expect(result.steps == 30)                         // a quarter second at 120 Hz
        #expect(result.mean.joints == 270)
        #expect(!result.multithreaded)
        #expect(Benchmark.report([result]).contains("multithreading off"))
    }

    @Test func standardRunsCoverEverySceneAtBothRates() {
        let runs = Benchmark.standardRuns
        #expect(runs.count == 3 * BenchmarkScene.allCases.count)
        #expect(Set(runs.map(\.id)).count == runs.count)
        for scene in BenchmarkScene.allCases {
            let mine = runs.filter { $0.scene == scene }
            #expect(mine.map(\.hertz) == [60, 120, 120])
            #expect(mine.map(\.substeps) == [4, 4, 2])
        }
    }

    @Test func liquidShowsUpInItsOwnColumn() {
        let result = Benchmark.run(BenchmarkRun(scene: .liquid), warmUp: 0, seconds: 0.2)
        #expect(result.mean.particles > 1900)
        #expect(result.mean.fluid > 0)
        let text = Benchmark.report([result], device: "Test machine")
        #expect(text.contains("Test machine"))
        #expect(text.contains("multithreading on"))
        #expect(text.contains("Liquid and bodies: a paddle wheel stirs about 2,000 liquid particles"))
        #expect(text.contains("60 Hz, 4 substeps"))
        #expect(text.contains("liquid "))
        #expect(text.contains("particles"))
    }

    @Test func numbersAreWrittenPlainly() {
        #expect(Benchmark.fixed(0.4126, 3) == "0.413")
        #expect(Benchmark.fixed(12, 1) == "12.0")
        #expect(Benchmark.fixed(0.9996, 3) == "1.000")
        #expect(Benchmark.fixed(-0.0001, 3) == "0.000")
        #expect(Benchmark.fixed(3.5, 0) == "4")
        #expect(Benchmark.grouped(1455) == "1,455")
        #expect(Benchmark.grouped(300) == "300")
        #expect(Benchmark.grouped(1_000_000) == "1,000,000")
        #expect(Benchmark.padded("ab", 5, alignRight: true) == "   ab")
    }
}
