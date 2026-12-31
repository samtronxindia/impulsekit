# Change log

Newest first.

## 0.1.2, 2026-12-31

No change to the engine.

- `ImpulseKitBenchmarks`, a second library in the package, times the engine on your own device. Five scenes: a pyramid of 300 boxes, 300 and 1,000 shapes in a turning drum, a liquid with rigid bodies in it, and 30 ragdolls. Each runs at 60 Hz, at 120 Hz, and at 120 Hz with 2 substeps. The report gives milliseconds per step in total and for each phase. See `Benchmarks`.
- `Samples/SwiftUI`: an iPhone and iPad app to open in Xcode. It draws every kind of shape, the joints and the liquid with SwiftUI's `Canvas`, uses a fixed time step at 60 or 120 Hz, lets a finger drag bodies and drop new ones, and has a screen that runs the benchmark and copies the result.
- Checked in a WebAssembly build of Swift 6.4: the benchmark's tests pass with the engine's and the examples', and the sample runs in a browser stand-in for SwiftUI, a full benchmark run included. Not checked: Xcode and an iPhone. No device has been timed yet.

## 0.1.1, 2026-12-30

No change to the engine.

- `Examples`: a stack of boxes, a bridge and a car to copy from. Each one is also a test.
- `AGENTS.md`: the whole public API on one page, for AI coding agents and the people who use them.
- `.spi.yml`, so that the Swift Package Index builds and hosts the documentation.
- Checked: the examples and the code in `AGENTS.md` compile and pass in a WebAssembly build of Swift 6.4. Not checked: Xcode.

## 0.1.0, 2026-12-30

First public release.

- Rigid bodies: convex shapes of up to eight corners with a radius, stacking, friction, bounce, sleeping, continuous collision.
- Joints: hinge, rod, spring, string, weld, slider, wheel and drag. Ready-made ropes, bridges, ragdolls and cars.
- `JointInfo.axialForce`: the signed force along a rod, spring or string.
- Particle liquid that pushes on bodies and is pushed back.
- `StepTrace`, a recording of one step, phase by phase.
- Checked: built with Xcode and run inside a game on an iPhone. All 128 tests pass in Xcode 27.3 on a Mac with Apple silicon, with Swift 6.4.
- Not checked: an iPad, and speed on a Mac.
