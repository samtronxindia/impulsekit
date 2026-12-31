import SwiftUI
import UIKit
import ImpulseKit
import ImpulseKitBenchmarks

/// Times the engine on this device and shows the result as text to copy.
///
/// The scenes and the timing are in the package's `ImpulseKitBenchmarks` library, so any app
/// can run the very same benchmark. This screen only starts the runs and shows what comes back.
struct BenchmarkView: View {
    @State private var results: [BenchmarkResult] = []
    @State private var current: BenchmarkRun?
    @State private var task: Task<Void, Never>?
    @State private var didCopy = false

    private var isRunning: Bool { current != nil }
    private var report: String { Benchmark.report(results, device: Device.summary) }

    /// True when the app was launched with the argument `-benchmark`. The benchmark then starts by
    /// itself and the report is printed, so a script can time a device that nobody touches:
    ///
    ///     xcrun devicectl device process launch --console --device "My iPhone" <bundle identifier> -benchmark
    static let runsAtLaunch = ProcessInfo.processInfo.arguments.contains("-benchmark")

    var body: some View {
        NavigationStack {
            List {
                Section {
                    Text("Runs \(BenchmarkScene.allCases.count) scenes at 60 and 120 steps per second and times every phase of every step. It takes up to a minute. Leave the app in front while it runs.")
                    if !Benchmark.isOptimizedBuild {
                        Label("This is a Debug build, which is many times slower. Run the Release build to get numbers that mean something.", systemImage: "exclamationmark.triangle.fill")
                            .foregroundStyle(.orange)
                    }
                    Button(isRunning ? "Stop" : "Run the benchmark") {
                        if isRunning { stop() } else { start() }
                    }
                    if let current {
                        ProgressView(value: Double(results.count), total: Double(Benchmark.standardRuns.count)) {
                            Text("\(current.scene.title), \(current.label)")
                        }
                    }
                }

                ForEach(BenchmarkScene.allCases) { scene in
                    let rows = results.filter { $0.run.scene == scene }
                    if !rows.isEmpty {
                        Section {
                            ForEach(rows) { row in
                                LabeledContent(row.run.label) {
                                    Text("\(format(row.mean.total)) ms  \(format(100 * row.frameShare, places: 1))%")
                                        .monospacedDigit()
                                }
                            }
                        } header: {
                            Text(scene.title)
                        } footer: {
                            Text("\(scene.detail.prefix(1).uppercased() + scene.detail.dropFirst()). Mean time per step, and its share of one frame at that rate.")
                        }
                    }
                }

                if !results.isEmpty && !isRunning {
                    Section("To paste") {
                        Button(didCopy ? "Copied" : "Copy the results", systemImage: didCopy ? "checkmark" : "doc.on.doc") {
                            UIPasteboard.general.string = report
                            didCopy = true
                        }
                        ScrollView(.horizontal) {
                            Text(report)
                                .font(.caption2.monospaced())
                                .textSelection(.enabled)
                        }
                    }
                }
            }
            .navigationTitle("Benchmark")
            .task {
                if Self.runsAtLaunch && results.isEmpty && !isRunning { start() }
            }
        }
    }

    private func start() {
        results = []
        didCopy = false
        task = Task {
            for run in Benchmark.standardRuns {
                if Task.isCancelled { break }
                current = run
                // A run blocks its thread for a few seconds, so it gets one of its own. Each run
                // builds its own world and uses it from that one thread only.
                let result = await Task.detached(priority: .userInitiated) { Benchmark.run(run) }.value
                if Task.isCancelled { break }
                results.append(result)
            }
            current = nil
            if Self.runsAtLaunch && results.count == Benchmark.standardRuns.count { printReport() }
        }
    }

    /// Writes the report to standard output between two marker lines, and to a file in the app's
    /// Documents folder, for a script to pick up.
    private func printReport() {
        let text = "=== ImpulseKit benchmark report begins ===\n\(report)\n=== ImpulseKit benchmark report ends ===\n"
        FileHandle.standardOutput.write(Data(text.utf8))
        if let documents = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask).first {
            try? Data(report.utf8).write(to: documents.appendingPathComponent("benchmark-report.txt"))
        }
    }

    private func stop() {
        task?.cancel()
        task = nil
        current = nil
    }

    private func format(_ value: Double, places: Int = 2) -> String {
        value.formatted(.number.precision(.fractionLength(places)))
    }
}

/// What the report says about the device it ran on.
@MainActor
enum Device {
    /// For example "iPhone17,1, iOS 27.2, 6 cores".
    static var summary: String {
        let cores = ProcessInfo.processInfo.activeProcessorCount
        var parts = [model, "\(UIDevice.current.systemName) \(UIDevice.current.systemVersion)",
                     cores == 1 ? "1 core" : "\(cores) cores"]
        if ProcessInfo.processInfo.isLowPowerModeEnabled { parts.append("Low Power Mode on") }
        return parts.joined(separator: ", ")
    }

    /// The hardware's own name for the model, such as "iPhone17,1".
    static var model: String {
        #if targetEnvironment(simulator)
        return "Simulator on a Mac, not a real device"
        #else
        var system = utsname()
        uname(&system)
        return withUnsafeBytes(of: &system.machine) { bytes in
            String(decoding: bytes.prefix { $0 != 0 }, as: UTF8.self)
        }
        #endif
    }
}

#Preview {
    BenchmarkView()
}
