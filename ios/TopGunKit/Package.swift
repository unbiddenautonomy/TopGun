// swift-tools-version:5.9
// TopGunKit: the pure logic of the TopGun app (blueprint 6.1). Foundation only, so `swift test` runs on Linux too.
import PackageDescription

let package = Package(
    name: "TopGunKit",
    platforms: [.iOS(.v17), .macOS(.v13)],
    products: [
        .library(name: "TopGunKit", targets: ["TopGunKit"]),
    ],
    targets: [
        .target(
            name: "TopGunKit",
            path: "Sources/TopGunKit",
            swiftSettings: [.enableExperimentalFeature("StrictConcurrency")]
        ),
        .testTarget(
            name: "TopGunKitTests",
            dependencies: ["TopGunKit"],
            path: "Tests/TopGunKitTests"
        ),
    ]
)
