# ImpulseKit

A 2D physics engine for iPhone, iPad and Mac, written in pure Swift with no dependencies.

<p align="center">
  <img src="Docs/demo.gif" width="300" alt="Basketballs thrown in an iPhone app bounce and come to rest, while a graph below draws one ball's height over time">
</p>

<p align="center"><em>An iPhone app built on ImpulseKit. The graph marks the peak of each bounce next to the height that the ball's bounciness predicts.</em></p>

- **Rigid bodies** with stacking, friction, bounce, sleeping and continuous collision.
- **Joints and springs**: hinge, rod, spring, string, weld, slider, wheel and drag, plus ready-made ropes, bridges, ragdolls and cars.
- **A particle liquid** that pushes on the bodies and is pushed back, so things float.
- **A step recorder** (`StepTrace`) that lets an app show what the solver did, phase by phase.

Version 0.1.0 is the first public release. The API can still change before 1.0.

## Add it to your app

You need Xcode 16 or later. The package supports iOS 17 and macOS 14, and later.

In Xcode, choose File > Add Package Dependencies, paste this address, and pick "Up to Next Minor Version" from 0.1.0:

```
https://github.com/samtronxindia/impulsekit
```

In a `Package.swift`:

```swift
dependencies: [
    .package(url: "https://github.com/samtronxindia/impulsekit.git", .upToNextMinor(from: "0.1.0")),
],
targets: [
    .target(name: "MyGame", dependencies: [.product(name: "ImpulseKit", package: "impulsekit")]),
]
```

## A first world

A ball that drops onto the ground and bounces, drawn with SwiftUI:

```swift
import SwiftUI
import ImpulseKit

@MainActor final class Game {
    let world = World()
    let ball: BodyID
    init() {
        let ground = world.addBody(BodyDef(type: .fixed))
        world.addShape(ground, .box(width: 10, height: 1, center: Vec2(0, -0.5)))
        ball = world.addBody(BodyDef(position: Vec2(0, 6)))
        world.addShape(ball, .circle(radius: 0.5), ShapeDef(restitution: 0.7))
    }
}

struct GameView: View {
    @State private var game = Game()
    var body: some View {
        TimelineView(.animation) { time in
            Canvas { context, size in                   // 50 points to the meter, y up
                let p = game.world.transform(game.ball).p
                let center = CGPoint(x: size.width / 2 + CGFloat(p.x) * 50, y: size.height - 100 - CGFloat(p.y) * 50)
                context.fill(Path(ellipseIn: CGRect(x: center.x - 25, y: center.y - 25, width: 50, height: 50)), with: .color(.red))
            }
            .onChange(of: time.date) { game.world.step(1 / 60) }
        }
    }
}
```

This takes one step per displayed frame, which is right at 60 Hz. For other refresh rates and for slow motion, collect the elapsed time and take whole steps from it.

## Examples

[`Examples`](Examples) has three small scenes to copy from: a stack of boxes, a bridge with a load on it, and a car that drives and brakes. Each one is also a test, so it is run with the others and keeps working.

## A sample app

[`Samples/SwiftUI`](Samples/SwiftUI) is a small iPhone and iPad app to open in Xcode and run. It draws every kind of shape, the joints and the liquid with SwiftUI's `Canvas`, steps the world with a fixed time step at 60 or 120 Hz, and lets a finger drag bodies and drop new ones. Its files are short and meant to be copied from.

## Benchmark

The package has a second library, `ImpulseKitBenchmarks`, that times the engine on your own device: a pyramid of 300 boxes, 300 and 1,000 shapes in a turning drum, a liquid with rigid bodies in it, and 30 ragdolls, each at 60 and 120 steps per second. The report gives milliseconds per step, in total and for each phase of the step.

The sample app has a screen that runs it and copies the result. [`Benchmarks`](Benchmarks) says what the scenes are, how to run them in your own code, and how to read the numbers.

On an iPhone 15 Pro Max, with the default settings, a step takes about 0.6 ms with 300 bodies, 2.5 ms with 1,000 moving shapes, and 1.4 ms with 1,953 liquid particles and 100 bodies in them. A frame at 60 Hz has 16.7 ms. The [results](Benchmarks/README.md#results) have every run and every phase.

## With an AI coding agent

A coding agent has not seen ImpulseKit before, so it will guess at names. [`AGENTS.md`](AGENTS.md) is one page with the whole public API and the rules that prevent the usual mistakes. To make your agent read it, paste these lines into your project's `AGENTS.md`, `CLAUDE.md` or whichever rules file your coding tool reads:

```
This project uses ImpulseKit, a 2D physics engine in Swift.
Before writing ImpulseKit code, read its agent guide and use only names that appear there:
https://raw.githubusercontent.com/samtronxindia/impulsekit/main/AGENTS.md
Releases after 0.1.0 also carry that file in the package checkout: .build/checkouts/impulsekit/AGENTS.md,
or in Xcode under DerivedData/<project>/SourcePackages/checkouts/impulsekit/AGENTS.md.
```

## Good to know

- **Units** are meters, kilograms, seconds and radians, with +y up. Sizes from 0.1 to 10 m behave best.
- **Always step with the same `dt`.** The same inputs then give the same results.
- **Ids are safe to keep.** `BodyID`, `ShapeID` and `JointID` stay valid as values. After the object is removed, setters do nothing and getters return zero.
- **Joints**: `world.addJoint(.hinge(world, a, b, at: point))`, and likewise `.rod`, `.spring`, `.string`, `.weld`, `.slider`, `.wheel` and `.drag`.
- **Assemblies**: `addRope`, `addBridge`, `addRagdoll` and `addCar` build the bodies and joints for you.
- **Joint forces**: `world.info(joint)` gives the force and torque of the last step. For a rod, spring or string, `axialForce` is positive when it is pulled and negative when it is squeezed.
- **Water**: `world.fluid.fill(AABB(lower: Vec2(0, 0), upper: Vec2(4, 2)))`, or `world.fluid.addParticle(at:)`.
- **Events**: after a step, `world.contactEvents` lists touches, separations and hard hits, for sounds and scores.
- **Threads**: use a world from one thread at a time. It spreads its own work over the cores.

## How a step works

`World.step` runs these in order. Each has its own milliseconds in `world.stats`, or its own frames in a `StepTrace`.

1. **Broadphase.** A tree of bounding boxes finds pairs of shapes that might touch. Boxes are padded, so most motion leaves the tree alone.
2. **Narrowphase.** The separating axis test finds one or two contact points and a normal for each pair. Each point keeps an identity from step to step, and its impulse with it.
3. **Prepare.** Everything that stays constant during the step: effective masses, softness, anchors.
4. **Substeps**, four by default. Each one applies forces to velocities, warm starts from the last impulses, solves joints and contacts one after another, moves the bodies, then relaxes, which removes the extra speed that pushed overlaps apart.
5. **Bounce.** Restitution, applied once from the speed before the hit.
6. **Finish.** Update boxes, break overloaded joints, and stop fast bodies at the first thing they would have passed through. Groups at rest fall asleep.
7. **Fluid.** Particles are pushed until no place is denser than water at rest, and they push on the bodies too.

### Where to read

| Files in `Sources/ImpulseKit` | What is there |
| --- | --- |
| `Dynamics/World+Step.swift` | The step itself. **Start here** |
| `Dynamics/World.swift`, `World+Bodies.swift`, `World+Queries.swift` | The public world: bodies, shapes, ray casts, explosions |
| `Dynamics/ContactSolver.swift`, `Softness.swift` | Contact impulses, friction, warm starting |
| `Dynamics/World+Sleep.swift`, `World+Continuous.swift` | Islands and sleeping, continuous collision |
| `Dynamics/StepTrace.swift` | The recording of one step, with its explanations |
| `Collision/BroadPhase.swift` | The bounding-box tree |
| `Collision/Narrowphase.swift`, `Manifold.swift` | Contact points |
| `Collision/ConvexShape.swift`, `Geometry.swift` | Shapes, mass, rays, time of impact |
| `Joints/JointSolver.swift`, `World+Joints.swift`, `Assemblies.swift` | The joints, their factories, and the ready-made ropes, bridges, ragdolls and cars |
| `Fluid/ParticleFluid.swift` | The liquid. Its opening comment explains the method and names the other files |
| `Core/` | Vectors, rotations, raw buffers, the parallel loop |

## Tests

Open the folder in Xcode, choose My Mac or a simulator, and press Command-U. Or run `swift test` in the folder.

The tests check the physics against theory where there is a formula for it, with numbers. The three examples in `Examples` run with them, and so do the tests of the benchmark's scenes.

## What has been checked

- This source has been built with Xcode and runs inside a game on an iPhone.
- All 128 engine tests pass in Xcode 27.3 on a Mac with Apple silicon, with Swift 6.4 (December 30, 2026). That is 111 test functions, some of them run with several inputs.
- All 124 test functions pass with `swift test` on the same Mac (December 31, 2026): the engine's 111, the three examples and the benchmark's 10.
- The code in `AGENTS.md` compiles and passes in a WebAssembly build of Swift 6.4. It has not yet been run in Xcode.
- The SwiftUI sample builds with Xcode 27.3 and runs on an iPhone 15 Pro Max. Dragging, dropping shapes and its step-rate switch have only been tried in a browser stand-in for SwiftUI.
- Speed has been measured on one device, an iPhone 15 Pro Max. It has not been measured on an iPad or a Mac.

## Limits

- Shapes are convex with at most eight corners. Build a concave body from several.
- Flush floor pieces act as one floor. Uneven joins between pieces can still catch a sliding corner.
- Very heavy bodies resting on very light ones look soft. More substeps help.
- Long chains of welds bend. At 4 substeps an 8 m beam of 16 pieces, held at one end, droops more than 5 m. At 16 substeps it droops 0.7 m. Use one body per rigid part, or set `world.substeps` to 8 or 16.
- A box lying flat on the floor does not float up when flooded, because no water gets under it.
- Continuous collision is always on against fixed bodies. Between two moving bodies it needs `isBullet`.
- Balls roll forever unless you give them damping. Fast bodies can skip thin sensors.
- The liquid is made to look right and to float things correctly. It is not a laboratory simulation of water.
- Results repeat exactly on the same build and kind of device. A different processor or compiler may round differently.

## Where the ideas come from

- The solver is the "soft step" scheme of Erin Catto's Solver2D and Box2D v3: constraints behave like very stiff, well-damped springs, and short substeps do more good than many iterations. Impulses are accumulated as in Catto's sequential impulses (2005).
- The liquid takes its density from a smoothing kernel, as in Smoothed Particle Hydrodynamics (Gingold and Monaghan, 1977), with one density constraint per particle, as in Position Based Fluids (Macklin and Müller, 2013), solved on velocities, as in Implicit Incompressible SPH (Ihmsen et al., 2014).

## License

MIT. See [LICENSE](LICENSE).
