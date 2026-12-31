import ImpulseKit

/// One thing to time: a scene, how many steps per second, and how many substeps in a step.
public struct BenchmarkRun: Sendable, Hashable, Identifiable {
    public var scene: BenchmarkScene
    /// Steps per simulated second. The step is `1 / hertz` seconds long.
    public var hertz: Int
    /// `World.substeps` for this run.
    public var substeps: Int

    public init(scene: BenchmarkScene, hertz: Int = 60, substeps: Int = 4) {
        self.scene = scene; self.hertz = hertz; self.substeps = substeps
    }

    public var id: String { "\(scene.rawValue)-\(hertz)-\(substeps)" }
    /// For example "120 Hz, 2 substeps".
    public var label: String { "\(hertz) Hz, \(substeps) substeps" }
    /// The time one frame has at this rate, in milliseconds: 16.7 at 60 Hz, 8.3 at 120 Hz.
    public var frameMilliseconds: Double { 1000 / Double(max(hertz, 1)) }
}

/// What one run measured.
public struct BenchmarkResult: Sendable, Identifiable {
    public var run: BenchmarkRun
    /// How many steps were timed.
    public var steps: Int
    /// Mean milliseconds per step, in total and by phase, as the engine's own `StepStats` reports them.
    /// Its counts are those of the last step, except `touchingContacts`, which is the mean.
    public var mean: StepStats
    /// The slowest single step, in milliseconds.
    public var worst: Double
    /// Whether the world was allowed to use several cores (`World.multithreaded`).
    public var multithreaded: Bool

    public var id: String { run.id }
    /// The mean step as a share of one frame at this rate: 0.25 is a quarter of the frame.
    public var frameShare: Double { mean.total / run.frameMilliseconds }
}

/// Times the scenes in `BenchmarkScene` with the engine's own per-phase clock.
///
/// ```swift
/// let results = Benchmark.standardRuns.map { Benchmark.run($0) }
/// print(Benchmark.report(results, device: "iPhone 17"))
/// ```
///
/// Time only an optimized build (Release in Xcode, `-c release` with SwiftPM). An unoptimized
/// build of Swift is many times slower and says nothing about the engine. `isOptimizedBuild` tells
/// you which one you have. A run blocks the thread it is called on, so call it off the main thread.
public enum Benchmark {
    /// Every scene at 60 Hz, at 120 Hz, and at 120 Hz with 2 substeps.
    ///
    /// Stiffness follows the substep rate, so 2 substeps at 120 Hz hold a pile up as well as
    /// 4 substeps at 60 Hz do, at about the same cost per second.
    public static let standardRuns: [BenchmarkRun] = BenchmarkScene.allCases.flatMap { scene in
        [BenchmarkRun(scene: scene, hertz: 60, substeps: 4),
         BenchmarkRun(scene: scene, hertz: 120, substeps: 4),
         BenchmarkRun(scene: scene, hertz: 120, substeps: 2)]
    }

    /// False when this code was compiled without optimization. Then the numbers mean nothing.
    public static var isOptimizedBuild: Bool {
        var optimized = true
        assert({ optimized = false; return true }())        // an optimized build drops this line
        return optimized
    }

    /// Builds the scene, steps it for `warmUp` seconds without timing, then times `seconds` more.
    public static func run(_ run: BenchmarkRun, multithreaded: Bool = true, warmUp: Float = 2, seconds: Float = 5) -> BenchmarkResult {
        let world = run.scene.makeWorld()
        world.substeps = max(1, run.substeps)
        world.multithreaded = multithreaded
        let hertz = Float(max(run.hertz, 1)), dt = 1 / hertz

        // Let the scene get going first: bodies land, the drum starts to turn, buffers reach their size.
        for _ in 0..<Int((max(warmUp, 0) * hertz).rounded()) { world.step(dt) }

        let steps = max(1, Int((max(seconds, 0) * hertz).rounded()))
        var sum = StepStats(), worst = 0.0, contacts = 0
        for _ in 0..<steps {
            world.step(dt)
            let stats = world.stats                          // the engine times each phase of every step
            sum.total += stats.total
            sum.broadPhase += stats.broadPhase
            sum.narrowPhase += stats.narrowPhase
            sum.solver += stats.solver
            sum.continuous += stats.continuous
            sum.fluid += stats.fluid
            worst = max(worst, stats.total)
            contacts += stats.touchingContacts
        }

        var mean = world.stats                               // keeps the counts of the last step
        let n = Double(steps)
        mean.total = sum.total / n
        mean.broadPhase = sum.broadPhase / n
        mean.narrowPhase = sum.narrowPhase / n
        mean.solver = sum.solver / n
        mean.continuous = sum.continuous / n
        mean.fluid = sum.fluid / n
        mean.touchingContacts = contacts / steps
        return BenchmarkResult(run: run, steps: steps, mean: mean, worst: worst, multithreaded: multithreaded)
    }

    /// The results as plain text with aligned columns, to paste into a post or an issue.
    /// `device` is a line of your own, such as "iPhone 17, iOS 27.2, 6 cores".
    public static func report(_ results: [BenchmarkResult], device: String = "") -> String {
        var lines = ["ImpulseKit benchmark"]
        if !device.isEmpty { lines.append(device) }
        let threads = results.allSatisfy(\.multithreaded) ? "on" : results.contains(where: \.multithreaded) ? "on in some runs" : "off"
        lines.append((isOptimizedBuild ? "Optimized build" : "NOT AN OPTIMIZED BUILD, so these numbers mean nothing")
            + ", multithreading \(threads). Sleeping is off in every scene.")
        lines.append("Milliseconds per step: mean (slowest), the mean as a share of one frame, then the mean by phase.")

        var scenes: [BenchmarkScene] = []
        for result in results where !scenes.contains(result.run.scene) { scenes.append(result.run.scene) }
        for scene in scenes {
            let rows = results.filter { $0.run.scene == scene }
            guard let first = rows.first else { continue }
            lines.append("")
            lines.append("\(scene.title): \(scene.detail)")
            var counts = "\(grouped(first.mean.bodies)) bodies, \(grouped(first.mean.touchingContacts)) contacts"
            if first.mean.joints > 0 { counts += ", \(grouped(first.mean.joints)) joints" }
            if first.mean.particles > 0 { counts += ", \(grouped(first.mean.particles)) particles" }
            lines.append(counts)
            for row in rows {
                let m = row.mean
                var line = "  " + padded(row.run.label, 19, alignRight: true)
                line += "  " + padded(fixed(m.total, 3), 8, alignRight: true)
                line += " " + padded("(" + fixed(row.worst, 3) + ")", 10)
                line += " " + padded(fixed(100 * row.frameShare, 1) + "%", 7, alignRight: true)
                line += "   broad " + fixed(m.broadPhase, 3) + "  narrow " + fixed(m.narrowPhase, 3) + "  solver " + fixed(m.solver, 3)
                line += "  sweep " + fixed(m.continuous, 3)
                if m.particles > 0 { line += "  liquid " + fixed(m.fluid, 3) }
                lines.append(line)
            }
        }
        return lines.joined(separator: "\n")
    }

    // MARK: Text without Foundation

    /// `value` with `places` digits after the point, rounded.
    static func fixed(_ value: Double, _ places: Int) -> String {
        guard value.isFinite else { return "?" }
        var scale = 1.0
        for _ in 0..<max(places, 0) { scale *= 10 }
        let scaled = (abs(value) * scale).rounded()
        let whole = (scaled / scale).rounded(.down)
        var digits = String(Int(scaled - whole * scale))
        while digits.count < places { digits = "0" + digits }
        return (value < 0 && scaled > 0 ? "-" : "") + String(Int(whole)) + (places > 0 ? "." + digits : "")
    }

    /// 1234567 as "1,234,567".
    static func grouped(_ value: Int) -> String {
        var out = "", count = 0
        for digit in String(abs(value)).reversed() {
            if count > 0 && count % 3 == 0 { out = "," + out }
            out = String(digit) + out
            count += 1
        }
        return (value < 0 ? "-" : "") + out
    }

    static func padded(_ text: String, _ width: Int, alignRight: Bool = false) -> String {
        let space = String(repeating: " ", count: max(0, width - text.count))
        return alignRight ? space + text : text + space
    }
}
