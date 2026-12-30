# Change log

Newest first.

## 0.1.0, 2026-12-30

First public release.

- Rigid bodies: convex shapes of up to eight corners with a radius, stacking, friction, bounce, sleeping, continuous collision.
- Joints: hinge, rod, spring, string, weld, slider, wheel and drag. Ready-made ropes, bridges, ragdolls and cars.
- `JointInfo.axialForce`: the signed force along a rod, spring or string.
- Particle liquid that pushes on bodies and is pushed back.
- `StepTrace`, a recording of one step, phase by phase.
- Checked: built with Xcode and run inside a game on an iPhone. All 128 tests pass in Xcode 27.3 on a Mac with Apple silicon, with Swift 6.4.
- Not checked: an iPad, and speed on a Mac.
