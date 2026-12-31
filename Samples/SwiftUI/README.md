# SwiftUI sample

A small iPhone and iPad app that shows ImpulseKit at work, in about 500 lines.

- **Playground** draws one world with SwiftUI's `Canvas`: every kind of shape, a bridge, a spring, a ragdoll and a pool of liquid. Drag a body with a finger. Tap an empty place to drop a new shape.
- **Benchmark** times the engine on the device in your hand and gives you the numbers as text to copy. See [`Benchmarks`](../../Benchmarks).

## Run it

You need Xcode 16 or later and a device or simulator on iOS 17 or later.

1. Open `ImpulseKitSample.xcodeproj`. It uses the package from this repository, two folders up, so there is nothing to download.
2. Select the ImpulseKitSample target, then Signing & Capabilities, and choose your team. If Xcode says the bundle identifier is taken, change it.
3. Choose your iPhone and press Run.

The scheme runs the Release build on purpose. Swift without optimization is many times slower, and the Benchmark screen would time the wrong thing. To use breakpoints, switch Run to Debug under Product > Scheme > Edit Scheme.

## Where to read

| File | What it shows |
| --- | --- |
| `Simulation.swift` | **Start here.** Building a world, the fixed time step, adding bodies, and dragging one with a finger |
| `WorldRenderer.swift` | Drawing every shape, the joints and the liquid, and mapping meters to points |
| `PlaygroundView.swift` | Tying the world to the screen's frame clock with `TimelineView` and `Canvas` |
| `BenchmarkView.swift` | Running the benchmark off the main thread and showing the report |

## Things worth copying

- **The fixed time step.** `Simulation.advance(to:)` is called once per displayed frame. It collects the time that has passed and takes whole steps of `1 / 60` s from it. The engine is never given the frame's own duration.
- **Meters, not points.** The room is 8 m wide. `Camera` turns meters into points and flips y, because the world has +y up and the screen has +y down.
- **Three cases to draw.** Every shape is 1 to 8 points and a radius: one point is a circle, two are a capsule or a line, more are a polygon. `WorldRenderer.draw` has one case for each.
- **Color from `userData`.** Each shape carries a number of yours. The sample stores the kind of shape in it and colors by it. Bodies that have fallen asleep are drawn gray.

## 60 and 120 Hz

The switch at the bottom chooses 60 or 120 steps per second. At 120 the sample uses 2 substeps instead of 4, which is the same number of substeps per second and so the same stiffness. Changing the rate starts the scene again, because a world should always be stepped with the same `dt`.

An iPhone with a 120 Hz screen only gives an app more than 60 frames per second if the app asks for it. `Info.plist` asks, with `CADisableMinimumFrameDurationOnPhone`.

## The benchmark without touching the device

Launch the app with the argument `-benchmark` and it opens on the Benchmark screen, runs at once, and prints the report between two marker lines. It also saves it as `benchmark-report.txt` in the app's Documents folder.

```
xcrun devicectl device process launch --console --device "My iPhone" com.samirtalegaon.ImpulseKitSample -benchmark
```

Use your own device name and the bundle identifier you built with. In Xcode the same argument goes under Product > Scheme > Edit Scheme > Run > Arguments.

## What has been checked

- Built with Xcode 27.3, Release, with no change to the code, and run on an iPhone 15 Pro Max with iOS 27.3.1 (December 31, 2026): the Playground came up, and the benchmark ran from the `-benchmark` argument.
- Dragging a body, dropping shapes and the 60 Hz / 120 Hz switch have been tried in a browser stand-in for SwiftUI, from a WebAssembly build of Swift 6.4. On the iPhone they have not yet been tried by hand.
