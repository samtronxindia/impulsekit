// swift-tools-version: 5.9
import PackageDescription

let package = Package(
    name: "ImpulseKit",
    platforms: [.iOS(.v17), .macOS(.v14)],
    products: [.library(name: "ImpulseKit", targets: ["ImpulseKit"])],
    targets: [
        .target(name: "ImpulseKit"),
        .testTarget(name: "ImpulseKitTests", dependencies: ["ImpulseKit"]),
    ]
)
