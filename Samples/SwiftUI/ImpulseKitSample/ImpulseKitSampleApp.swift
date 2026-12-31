import SwiftUI

/// A small app that shows ImpulseKit at work.
///
/// - Playground: one world drawn with SwiftUI's `Canvas`. Every kind of shape, a few joints
///   and a pool of liquid. Start reading at `Simulation.swift`.
/// - Benchmark: times the engine on the device in your hand and gives you the numbers to copy.
@main
struct ImpulseKitSampleApp: App {
    private enum Screen { case playground, benchmark }

    /// Launched with the argument `-benchmark`, the app opens on the Benchmark screen, which then starts by itself.
    @State private var screen = BenchmarkView.runsAtLaunch ? Screen.benchmark : Screen.playground

    var body: some Scene {
        WindowGroup {
            TabView(selection: $screen) {
                PlaygroundView()
                    .tabItem { Label("Playground", systemImage: "square.on.circle") }
                    .tag(Screen.playground)
                BenchmarkView()
                    .tabItem { Label("Benchmark", systemImage: "stopwatch") }
                    .tag(Screen.benchmark)
            }
        }
    }
}
