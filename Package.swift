// swift-tools-version: 5.9
import PackageDescription

let package = Package(
    name: "ImpulseKit",
    platforms: [.iOS(.v17), .macOS(.v14)],
    products: [.library(name: "ImpulseKit", targets: ["ImpulseKit"])],
    targets: [
        .target(name: "ImpulseKit"),
        .testTarget(name: "ImpulseKitTests", dependencies: ["ImpulseKit"]),
        // Small scenes to copy from. Each one is also a test, so they keep working.
        .testTarget(name: "ImpulseKitExamples", dependencies: ["ImpulseKit"], path: "Examples", exclude: ["README.md"]),
    ]
)
