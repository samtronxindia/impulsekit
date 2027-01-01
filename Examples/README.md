# Examples

Small scenes to copy from. Each file builds its world in a function and then checks, in a test, that the scene does what it should. So the examples are run with the rest of the tests and cannot go stale.

| File | Shows |
| --- | --- |
| [`StackOfBoxes.swift`](StackOfBoxes.swift) | Bodies, shapes, stepping, sleeping |
| [`Bridge.swift`](Bridge.swift) | A ready-made bridge, its joints, and the force in a joint |
| [`Car.swift`](Car.swift) | A ready-made car, driving and braking |
| [`Flight.swift`](Flight.swift) | Air drag, a predicted path for aiming, a rocket engine and its fuel |
| [`SaveAndRestore.swift`](SaveAndRestore.swift) | A save file in the middle of the action, and a rewind button |

To run only these, use `swift test --filter ImpulseKitExamples`. In Xcode, Command-U runs them with the engine's tests.

To use one in an app, copy its `make…` function, keep the world it returns, and call `world.step(1 / 60)` once per frame. The examples import only `ImpulseKit`, so they use nothing that your app cannot.
