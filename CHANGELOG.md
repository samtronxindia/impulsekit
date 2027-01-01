# Change log

Newest first.

## 0.2.0, 2027-01-01

Flight, and saving a world. Also covers 0.1.1 and 0.1.2 below, which were never released on their own.

- `world.flight`: air and wind, drag, the lift of a spinning ball, wings with stall and control surfaces, propellers, rocket engines with gimbal and fuel, planets with gravity toward a point, and orbits. Off until used: a world that does not fly steps as before.
- `world.predictPath`: where a thrown body will go, with drag and spin, for aiming lines.
- `world.snapshot()` and `world.restore(_:)`: the whole state of a world, for undo, rewind and, with `snapshot.bytes`, save files. A restored world goes on exactly as the first one did. This is saved format 1.
- Ids, and the ready-made `Rope`, `Bridge`, `Ragdoll` and `Car`, are `Codable`.
- `airDragged`, the drag formula that bodies and predictions share, is public.
- The parallel loop compiles without a warning under complete concurrency checking.
- `Examples/Flight.swift`: a thrown ball with its predicted path, and a rocket. `Examples/SaveAndRestore.swift`: a save file and a rewind button. README and `AGENTS.md` cover both.
- Nothing was removed or renamed.
- Checked: in a WebAssembly build of Swift, all 225 test functions pass (the engine's 208, seven examples and the benchmark's 10), and so does the new code in `AGENTS.md`. On a Mac with Xcode 27.3, before saving was added: the 214 tests of that time pass, and the SwiftUI sample builds in Release. Flight runs in an iPhone app.
- Not checked: saving in Xcode and on an iPhone. The benchmark was not timed again.

## 0.1.2, 2026-12-31

No change to the engine.

- `ImpulseKitBenchmarks`, a second library in the package, times the engine on your own device. Five scenes: a pyramid of 300 boxes, 300 and 1,000 shapes in a turning drum, a liquid with rigid bodies in it, and 30 ragdolls. Each runs at 60 Hz, at 120 Hz, and at 120 Hz with 2 substeps. The report gives milliseconds per step in total and for each phase. See `Benchmarks`.
- `Samples/SwiftUI`: an iPhone and iPad app to open in Xcode. It draws every kind of shape, the joints and the liquid with SwiftUI's `Canvas`, uses a fixed time step at 60 or 120 Hz, lets a finger drag bodies and drop new ones, and has a screen that runs the benchmark and copies the result.
- First numbers, from an iPhone 15 Pro Max: about 0.6 ms per step with 300 bodies, 2.5 ms with 1,000 moving shapes, and 1.4 ms with 1,953 liquid particles and 100 bodies. See `Benchmarks`.
- Checked: all 124 test functions pass with `swift test` on a Mac and in a WebAssembly build of Swift 6.4. The sample builds with Xcode 27.3 and runs on an iPhone 15 Pro Max, the benchmark included. Dragging, dropping shapes and the step-rate switch have only been tried in a browser stand-in for SwiftUI.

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
