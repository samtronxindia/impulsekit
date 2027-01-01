// swift-tools-version: 5.9
import PackageDescription

let package = Package(
    name: "ImpulseKit",
    platforms: [.iOS(.v17), .macOS(.v14)],
    products: [
        .library(name: "ImpulseKit", targets: ["ImpulseKit"]),
        // Scenes and a runner for timing the engine on your own device. Not needed to use the engine.
        .library(name: "ImpulseKitBenchmarks", targets: ["ImpulseKitBenchmarks"]),
    ],
    targets: [
        .target(name: "ImpulseKit"),
        .target(name: "ImpulseKitBenchmarks", dependencies: ["ImpulseKit"], path: "Benchmarks", exclude: ["README.md", "Results"]),
        .testTarget(name: "ImpulseKitTests", dependencies: ["ImpulseKit"]),
        .testTarget(name: "ImpulseKitBenchmarksTests", dependencies: ["ImpulseKit", "ImpulseKitBenchmarks"]),
        // Small scenes to copy from. Each one is also a test, so they keep working.
        .testTarget(name: "ImpulseKitExamples", dependencies: ["ImpulseKit"], path: "Examples", exclude: ["README.md"]),
    ]
)
