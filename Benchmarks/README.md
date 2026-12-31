# Benchmarks

`ImpulseKitBenchmarks` is a second, small library in this package. It times the engine on your own device: five scenes, a runner, and a report as plain text. It reads the engine's own clock, which times every phase of every step, so the numbers say where the time goes and not only how much there is.

You do not need it to use the engine. An app that only imports `ImpulseKit` does not get it.

## The scenes

| Scene | What is in it | What it tells you |
| --- | --- | --- |
| Pyramid | 300 boxes stacked 24 rows high, at rest | What it costs to hold a pile up |
| Tumbler | 300 boxes, balls, capsules and hexagons in a turning drum | Everything moving, with contacts that come and go |
| Big tumbler | 1,000 of the same in a larger drum | How the cost grows with the number of bodies |
| Liquid and bodies | A paddle wheel stirs about 2,000 liquid particles and 100 boxes and balls | The liquid and rigid bodies working at the same time |
| Ragdolls | 30 ragdolls dropped on pegs: 300 bodies and 270 hinges | Joints with limits |

Sleeping is switched off in every scene. Bodies at rest normally fall asleep and cost nothing, which would make a resting pile look free. With sleeping off, every body and every contact is solved in every step.

Every scene builds exactly the same world on every run and every device. Each one is in [`Scenes.swift`](Scenes.swift), in about twenty lines, and can be read as one more example.

## The runs

Each scene is timed three times:

| Run | Why |
| --- | --- |
| 60 Hz, 4 substeps | The engine's defaults, on a 60 Hz screen |
| 120 Hz, 4 substeps | The same settings on a 120 Hz screen: twice as many steps per second |
| 120 Hz, 2 substeps | Stiffness follows the substep rate, and 2 substeps at 120 Hz are as many per second as 4 at 60 Hz |

A run steps its scene for 2 seconds without timing, so that bodies land and buffers reach their size, and then times 5 seconds.

## Run it on an iPhone or iPad

Open [`Samples/SwiftUI/ImpulseKitSample.xcodeproj`](../Samples/SwiftUI), run it on your device, and choose the Benchmark tab. Press "Run the benchmark", wait, and press "Copy the results". The scheme runs the Release build, which is the one to time.

A script can do the same with nobody touching the device: launched with the argument `-benchmark`, the app runs the benchmark at once and prints the report. The sample's README has the command.

## Run it in your own code

Add the product `ImpulseKitBenchmarks` to your target, next to `ImpulseKit`.

```swift
import ImpulseKitBenchmarks

let results = Benchmark.standardRuns.map { Benchmark.run($0) }
print(Benchmark.report(results, device: "iPhone 17, iOS 27.2, 6 cores"))
```

Or one run of your own:

```swift
let result = Benchmark.run(BenchmarkRun(scene: .tumbler, hertz: 120, substeps: 2))
result.mean.total        // milliseconds per step, mean
result.mean.solver       // and by phase: .broadPhase .narrowPhase .solver .continuous .fluid
result.worst             // the slowest single step
result.frameShare        // the mean step as a share of one frame: 0.25 is a quarter of it
```

- Time an optimized build only: Release in Xcode, or `-c release` with SwiftPM. Swift without optimization is many times slower and says nothing about the engine. `Benchmark.isOptimizedBuild` tells you which one you have, and the report says so in its third line.
- A run blocks its thread for a few seconds. Call it off the main thread, as the sample app does.
- Low Power Mode and a hot device both slow a phone down. Time it cool and plugged in or well charged.

## How to read a report

```
Tumbler: 300 boxes, balls, capsules and hexagons in a turning drum
301 bodies, 526 contacts
    60 Hz, 4 substeps     mean (slowest)    share   broad ...  narrow ...  solver ...  sweep ...
```

- **mean (slowest)**: milliseconds per step. The slowest step matters as much as the mean, because one slow step is one dropped frame.
- **share**: the mean step as a share of one frame at that rate. A frame is 16.7 ms at 60 Hz and 8.3 ms at 120 Hz. Drawing needs its part of the frame too.
- **broad**: finding the pairs of shapes that are close. **narrow**: finding where they touch. **solver**: contacts and joints, the substeps, and sleeping. **sweep**: continuous collision for fast bodies. **liquid**: the particles.
- The body count includes the fixed ground or the drum.

The contact and joint solver runs on one core. The narrow phase, the box updates and the liquid use several. So the solver's share is the part that a faster single core helps, and the rest is the part that more cores help.

## Results

### iPhone 15 Pro Max

`iPhone16,2`, iOS 27.3.1, 6 cores. Release build from Xcode 27.3, commit `77390cc`, December 31, 2026. Mean milliseconds per step, and that as a share of one frame at the rate.

| Scene | 60 Hz, 4 substeps | 120 Hz, 4 substeps | 120 Hz, 2 substeps |
| --- | --- | --- | --- |
| Pyramid: 300 boxes at rest | 0.58 ms, 3.5% | 0.57 ms, 6.8% | 0.32 ms, 3.8% |
| Tumbler: 300 moving shapes | 0.64 ms, 3.9% | 0.49 ms, 5.9% | 0.38 ms, 4.5% |
| Big tumbler: 1,000 moving shapes | 2.48 ms, 14.9% | 1.63 ms, 19.6% | 1.38 ms, 16.6% |
| Liquid and bodies: 1,953 particles, 100 bodies | 1.37 ms, 8.2% | 1.28 ms, 15.3% | 1.26 ms, 15.1% |
| Ragdolls: 300 bodies, 270 hinges | 0.19 ms, 1.1% | 0.16 ms, 1.9% | 0.11 ms, 1.3% |

The slowest single step in any run took 2.97 ms (big tumbler at 60 Hz). At 120 Hz the slowest took 2.76 ms (pyramid with 4 substeps), a third of that frame.

What the phases show:

- **A pile at rest is all solver.** Of the pyramid's 0.58 ms, 0.53 ms is the contact solver. With half the substeps it takes a little over half the time: 0.32 ms against 0.57 ms at 120 Hz.
- **A thousand moving shapes spread the time out.** At 60 Hz: broad phase 0.80 ms, narrow phase 0.19 ms, solver 0.87 ms, continuous collision 0.62 ms.
- **The liquid costs the same per step whatever the substeps.** It took 1.2 to 1.3 ms of its scene in all three runs. So at 120 Hz it takes about twice the time per second that it takes at 60 Hz, and fewer substeps do not make it cheaper.

This is one phone and one report. The whole report, with every phase and the slowest step of every run, is in [`Results/iPhone16,2.txt`](Results/iPhone16,2.txt). Drawing is not in these numbers.

## What has been checked

- Tests in `Tests/ImpulseKitBenchmarksTests` check that every scene holds what it says and still behaves after a few seconds: the pyramid stays up, nothing leaves the drums, the liquid stays in its tank and keeps moving, no hinge breaks. They also check that the phases of a step add up to its total.
- The tests do not check speed, which depends on the machine.
- The tests pass with `swift test` on a Mac and in a WebAssembly build of Swift 6.4.
