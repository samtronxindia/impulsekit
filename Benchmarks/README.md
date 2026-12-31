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

No device has been timed with this version yet. Numbers will be listed here with the device, the system version and the commit they were measured on.

## What has been checked

- Tests in `Tests/ImpulseKitBenchmarksTests` check that every scene holds what it says and still behaves after a few seconds: the pyramid stays up, nothing leaves the drums, the liquid stays in its tank and keeps moving, no hinge breaks. They also check that the phases of a step add up to its total.
- The tests do not check speed, which depends on the machine.
