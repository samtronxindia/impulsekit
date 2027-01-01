# ImpulseKit for coding agents

Read this page before you write code that uses ImpulseKit. It lists the public API of version 0.2 with its exact names. If a name is not on this page, it does not exist: do not borrow one from Box2D, SpriteKit or Chipmunk.

People can read it too. The [README](README.md) is the gentler start, [`Examples`](Examples) has scenes that are also tests, and [`Samples/SwiftUI`](Samples/SwiftUI) is a whole app that draws a world and lets a finger drag bodies.

## Rules that prevent most mistakes

1. Units are meters, kilograms, seconds and radians. **+y is up**, and gravity is `Vec2(0, -9.81)` by default. A screen has y down, so flip y when you draw.
2. Sizes from 0.1 m to 10 m behave best. Never use points or pixels as meters. Pick a drawing scale, such as 50 points per meter.
3. Every number is a `Float`. `Vec2` is `SIMD2<Float>`: write `Vec2(1, 2)`, with no labels. Convert to `CGFloat` only when you draw.
4. Call `world.step(dt)` with the same `dt` every time, such as `1 / 60`. For other frame rates, collect the elapsed time and take whole steps (see "Fixed time step").
5. Use a `World` from one thread at a time. It is a class and not `Sendable`. In a SwiftUI app, keep it in a `@MainActor` class.
6. Every shape is convex with at most 8 corners. To make a concave body, give one body several shapes.
7. Bodies, shapes and joints are ids (`BodyID`, `ShapeID`, `JointID`), not objects. Read and change them through the world: `world.transform(id)`, not `body.position`.
8. Ids are safe to keep. After the thing is removed, setters do nothing and getters return zero. Ask `world.isValid(id)`.
9. Place the bodies first and then make the joint. The joint factories take world points and read where the bodies are at that moment.
10. A shape's friction, bounce and density cannot be changed after `addShape`: remove the shape and add a new one. A body's damping, `gravityScale`, `fixedRotation`, `isBullet` and `userData` are set in its `BodyDef` and have no setters.
11. Bodies at rest fall asleep, and wake when something touches or changes them. You do not manage this.

## A complete world

```swift
import ImpulseKit

let world = World()

let ground = world.addBody(BodyDef(type: .fixed))
world.addShape(ground, .box(width: 20, height: 1, center: Vec2(0, -0.5)))   // top at y = 0

let ball = world.addBody(BodyDef(position: Vec2(0, 5)))
world.addShape(ball, .circle(radius: 0.5), ShapeDef(density: 1, friction: 0.6, restitution: 0.5))

for _ in 0..<120 { world.step(1 / 60) }        // 2 seconds

let position = world.transform(ball).p         // Vec2: where the body's origin is
let angle = world.transform(ball).q.angle      // radians, counterclockwise
```

## The API

Below, `id` stands for a `BodyID` and `joint` for a `JointID`. Results are shown after `->`.

### World

```swift
let world = World()
world.gravity                  // Vec2, default (0, -9.81)
world.substeps                 // Int, default 4. More makes stacks and joints stiffer, and costs time
world.warmStarting             // Bool, default true
world.allowSleep               // Bool, default true
world.continuousCollision      // Bool, default true
world.multithreaded            // Bool, default true
world.restitutionThreshold     // Float, m/s. Contacts slower than this do not bounce. Default 1
world.hitSpeedThreshold        // Float, m/s. Touches faster than this report a .hit event. Default 1
world.fluid                    // the liquid, see below
world.flight                   // air, wings, rockets and planets, see below

world.step(_ dt: Float, trace: StepTrace? = nil)

// Read-only, about the last step
world.contactEvents            // [ContactEvent]
world.brokenJoints             // [JointID]: joints that passed their breakForce and were removed
world.stats                    // StepStats: .total .broadPhase .narrowPhase .solver .continuous .fluid in milliseconds,
                               // and counts: .bodies .awakeBodies .shapes .contacts .touchingContacts .joints .particles .islands
```

### Bodies

```swift
// BodyType: .fixed never moves. .kinematic moves at the velocity you set and is never pushed.
// .dynamic is moved by forces and collisions.
var def = BodyDef(type: .dynamic, position: Vec2(0, 1), angle: 0)   // all optional: .dynamic, .zero and 0 by default
def.linearVelocity = .zero
def.angularVelocity = 0
def.linearDamping = 0
def.angularDamping = 0
def.gravityScale = 1
def.fixedRotation = false
def.allowSleep = true
def.isBullet = false           // true: swept collision against other moving bodies too
def.userData = 0               // UInt64, yours to use

world.addBody(def) -> BodyID
world.removeBody(id)           // also removes its shapes and joints
world.isValid(id) -> Bool

world.type(id) -> BodyType
world.transform(id) -> Transform      // .p is the body's origin, .q.angle its angle
world.center(id) -> Vec2              // center of mass
world.mass(id) -> Float               // 0 for fixed and kinematic bodies
world.inertia(id) -> Float
world.linearVelocity(id) -> Vec2
world.angularVelocity(id) -> Float
world.isAwake(id) -> Bool
world.userData(id) -> UInt64
world.kineticEnergy() -> Float        // joules, all awake bodies together

world.setType(id, .kinematic)
world.setTransform(id, position: Vec2(0, 1), angle: 0)   // teleports. To move something, prefer velocities
world.setLinearVelocity(id, Vec2(1, 0))
world.setAngularVelocity(id, 2)
world.applyForce(id, Vec2(0, 10))                        // newtons. Acts during the next step, then clears
world.applyForce(id, Vec2(0, 10), at: Vec2(0.2, 1))      // at a world point
world.applyTorque(id, 5)
world.applyImpulse(id, Vec2(0, 2))                       // changes the velocity at once
world.applyImpulse(id, Vec2(0, 2), at: Vec2(0.2, 1))
world.applyAngularImpulse(id, 0.5)
world.wake(id)
```

A dynamic body with no shapes weighs 1 kg.

### Shapes

```swift
var def = ShapeDef(density: 1, friction: 0.6, restitution: 0)   // these are the defaults
def.isSensor = false           // true: detects overlap but does not push
def.filter = Filter(category: 1, mask: .max, group: 0)
def.userData = 0

// Geometry, in the body's own frame
ConvexShape.circle(radius: 0.5)                                  // optional center: Vec2
ConvexShape.box(width: 1, height: 2)                             // optional center:, angle:, cornerRadius:
ConvexShape.capsule(from: Vec2(0, 0), to: Vec2(1, 0), radius: 0.1)
ConvexShape.segment(from: Vec2(-10, 0), to: Vec2(10, 0))         // a line with no thickness, for fixed ground and walls
ConvexShape.regularPolygon(sides: 6, radius: 0.5)                // 3 to 8 sides
ConvexShape.polygon([Vec2(0, 0), Vec2(1, 0), Vec2(0.5, 1)])      // -> ConvexShape?  optional radius:

world.addShape(id, .circle(radius: 0.5), def) -> ShapeID         // the def is optional
world.removeShape(shape)
world.isValid(shape) -> Bool
world.body(of: shape) -> BodyID
```

- Density is in kg/m², because the world is flat.
- `polygon` takes any points and returns their convex hull, cut down to 8 corners. It returns nil when the points are nearly on one line. A concave outline does not fail: it loses its dents.
- When two shapes touch, the friction is the geometric mean of the two and the bounce is the larger of the two.
- Two shapes collide when each one's `category` is in the other's `mask`. Equal nonzero `group`s override that: positive always collide, negative never.

### Joints

Each factory takes two bodies and world points, and returns a `JointDef` that you can change before adding it.

```swift
JointDef.hinge(world, a, b, at: Vec2(0, 1))
JointDef.rod(world, a, b, from: Vec2(0, 1), to: Vec2(2, 1))
JointDef.spring(world, a, b, from: Vec2(0, 1), to: Vec2(2, 1), hertz: 2, dampingRatio: 0.5)
JointDef.string(world, a, b, from: Vec2(0, 1), to: Vec2(2, 1), maxLength: 3)     // maxLength is optional: nil means the present distance
JointDef.weld(world, a, b, at: Vec2(1, 1))
JointDef.slider(world, a, b, at: Vec2(1, 1), axis: Vec2(1, 0))
JointDef.wheel(world, chassis, wheel, at: Vec2(1, 0.3), axis: Vec2(0, 1), hertz: 4, dampingRatio: 0.7)
JointDef.drag(world, ground: ground, b, at: Vec2(1, 1), maxForce: 500)           // pulls b toward a moving target

var def = JointDef.hinge(world, a, b, at: Vec2(0, 1))
def.enableLimit = true
def.lowerLimit = -0.5          // radians for a hinge; meters for a rod, string, slider or wheel
def.upperLimit = 0.5
def.enableMotor = true
def.motorSpeed = 2             // rad/s for a hinge or wheel; m/s for a slider
def.maxMotorForce = 50         // N·m for a hinge or wheel; N for a slider
def.springHertz = 0            // 0 is rigid
def.dampingRatio = 0.7
def.collideConnected = false   // the default: the two bodies do not collide with each other
def.breakForce = .infinity     // newtons. Past this the joint is removed and listed in world.brokenJoints
def.userData = 0

world.addJoint(def) -> JointID          // not valid if either body is gone or both are the same
world.removeJoint(joint)
world.isValid(joint) -> Bool

world.setTarget(joint, Vec2(2, 3))                                 // drag joints
world.setMotor(joint, enabled: true, speed: 2, maxForce: 50)
world.setSpring(joint, hertz: 3, dampingRatio: 0.5)
world.setLimits(joint, enabled: true, lower: -1, upper: 1)
world.setLength(joint, 2)                                          // rod, spring, string

world.info(joint) -> JointInfo?         // nil when the joint is gone
// .kind .bodyA .bodyB
// .anchorA .anchorB    world points
// .force               newtons, over the last step
// .axialForce          rod, spring, string: positive when pulled, negative when squeezed. Zero for other kinds
// .torque              N·m
// .value               the present angle, travel or length, by kind
// .isSpring
```

`JointInfo.kind` uses these names: `.distance` (rod, spring, string), `.revolute` (hinge), `.prismatic` (slider), `.weld`, `.wheel`, `.mouse` (drag).

### Ready-made assemblies

```swift
world.addRope(from: Vec2(0, 5), to: Vec2(3, 5), segments: 12) -> Rope       // optional thickness:, anchorA:, anchorB: (bodies to hinge the ends to)
world.addBridge(from: Vec2(-4, 0), to: Vec2(4, 0), planks: 16, ground: ground) -> Bridge   // optional thickness:
world.addRagdoll(at: Vec2(0, 2)) -> Ragdoll     // 1.8 m tall, hips at the point. Optional scale:
world.addCar(at: Vec2(0, 0.8)) -> Car           // 2.5 m long, wheels 0.4 m below the point, faces +x. Optional scale:

rope.bodies, rope.joints
bridge.planks, bridge.joints
doll.head, doll.torso, doll.arms, doll.legs, doll.bodies, doll.joints
car.chassis, car.wheels, car.motorJoints, car.topWheelSpeed, car.torque

car.drive(world, throttle: 1)   // -1 full reverse ... 1 full ahead. 0 lets it roll
car.brake(world)
```

The parts of one assembly never collide with each other.

### Liquid

```swift
world.fluid.config.spacing = 0.1          // meters between particles. Smaller is finer and slower
world.fluid.config.density = 1            // shapes with a lower density float
world.fluid.config.viscosity = 0.05       // 0 is thin like water, 1 is thick like honey
world.fluid.config.surfaceTension = 0.1   // 0...1
world.fluid.config.maxParticles = 20_000

world.fluid.fill(AABB(lower: Vec2(0, 0), upper: Vec2(2, 1))) -> Int   // how many were added. Optional velocity:, tag:
world.fluid.addParticle(at: Vec2(1, 2))                               // optional velocity:, tag:
world.fluid.removeAll()
world.fluid.removeOutside(AABB(lower: Vec2(-10, -10), upper: Vec2(10, 10)))
world.fluid.applyRadialImpulse(at: Vec2(1, 0.5), radius: 0.5, strength: 1)   // m/s at the center; negative pulls
world.fluid.drag(at: Vec2(1, 0.5), radius: 0.3, velocity: Vec2(1, 0))        // stir with a finger

world.fluid.count -> Int
world.fluid.positions -> UnsafeBufferPointer<Vec2>     // also .velocities, and .tags (UInt8)
world.fluid.pressure(i) -> Float
world.fluid.isAsleep -> Bool
```

- `world.step` moves the liquid. There is nothing else to call.
- The liquid needs walls. Build a tank from `.segment` or `.box` shapes on a fixed body. `fill` does not look for shapes in the way.
- `positions`, `velocities` and `tags` are valid until the next step or edit, and their order changes between steps. Read them right after a step and do not keep them.

### Flight

Everything is on `world.flight`, and off until used. `plane`, `rocket` and `ball` below are `BodyID`s. Positions and directions on a body are in the body's own frame. Angles are radians, counterclockwise.

```swift
// The air. A vacuum until you set it
world.flight.air = .earth                                      // 1.225 kg/m³. Also .vacuum
world.flight.air = Air(density: 1.225, scaleHeight: 8500, wind: Vec2(5, 0))   // all optional. scaleHeight 0: the same at every height
world.flight.groundLevel = 0                                   // altitude is measured from this y when there are no planets

// Drag: a body feels no air until it has a drag area (drag coefficient × frontal area, m²)
world.flight.setDrag(ball, area: Flight.ballDragArea(radius: 0.11))      // optional center: behind the center of mass, it points the body into the wind. area: nil takes it off
world.flight.dragArea(of: ball) -> Float
world.flight.setSpinLift(ball, radius: 0.11)                   // a spinning ball curves. radius: nil takes it off
world.flight.spinLiftRadius(of: ball) -> Float
Flight.ballDragArea(radius: 0.11, coefficient: 0.47) -> Float  // the coefficient is optional
Flight.terminalSpeed(mass: 0.4, dragArea: 0.018) -> Float      // optional density:, gravity:
Flight.spinLiftCoefficient(0.2) -> Float

// Wings. A plane that flies to the right has its nose at +x
let wing = world.flight.addWing(plane, Flight.Wing(position: Vec2(0.2, 0), angle: 0.03, area: 16))   // -> Flight.WingID. Optional airfoil:, controlEffect:
let foil = Flight.Airfoil(aspectRatio: 7, stallAngle: 0.27, zeroLiftAngle: 0, profileDrag: 0.01, efficiency: 0.8)   // these are the defaults
foil.maxLift, foil.liftSlope
foil.coefficients(at: 0.1)                                     // .lift .drag .isStalled. Flight.Wing has the same method, with an optional deflection:
world.flight.setDeflection(wing, -0.1)                         // elevator or flap. On a tail, negative raises the nose
world.flight.deflection(wing) -> Float
world.flight.wing(wing) -> Flight.Wing?
world.flight.wingState(wing)                                   // .angleOfAttack .liftCoefficient .dragCoefficient .isStalled .airspeed .lift .drag
world.flight.removeWing(wing)

// Propellers. They need air, and pull less as the plane gets faster
let prop = world.flight.addPropeller(plane, Flight.Propeller(position: Vec2(2, 0), staticThrust: 3000, topSpeed: 70))   // -> Flight.PropellerID. Optional angle:
world.flight.setThrottle(prop, 0.6)                            // 0...1
world.flight.throttle(prop) -> Float
world.flight.removePropeller(prop)

// Rocket engines and fuel
let engine = world.flight.addThruster(rocket, Flight.Thruster(position: Vec2(0, -2), maxThrust: 6000, exhaustSpeed: 100, maxGimbal: 0.1))   // -> Flight.ThrusterID
// Optional: position:, direction: (default +y: which way it pushes the body), exhaustSpeed: (default infinity: burns no fuel), maxGimbal: (default 0)
world.flight.setThrottle(engine, 1)
world.flight.throttle(engine) -> Float
world.flight.setGimbal(engine, 0.05)
world.flight.gimbal(engine) -> Float
world.flight.thrust(engine) -> Vec2                            // newtons, world axes
world.flight.setFuel(rocket, 200)                              // kilograms. Counts as mass and burns away. Optional at: where the tank sits
world.flight.fuel(rocket) -> Float
world.flight.removeThruster(engine)
Flight.deltaV(exhaustSpeed: 100, fullMass: 300, emptyMass: 100) -> Float

world.flight.isValid(wing) -> Bool                             // also for propellers and thrusters

// Planets. They pull on every dynamic body, on top of world.gravity
world.gravity = .zero
let planet = Flight.Planet(radius: 900)                        // optional center:, surfaceGravity: (default 9.81)
world.flight.planets = [planet]                                // gravity only: add the ground as a shape yourself
planet.mu, planet.gravity(at: p), planet.altitude(at: p)
planet.circularSpeed(atRadius: r), planet.escapeSpeed(atRadius: r), planet.period(atRadius: r)   // r from the center

// Orbits: where a path leads with the engine off
let orbit = Flight.Orbit(around: planet, position: world.center(rocket), velocity: world.linearVelocity(rocket))
orbit.apoapsisHeight, orbit.periapsisHeight                    // above the ground. .apoapsis and .periapsis are from the center
orbit.period, orbit.timeToApoapsis, orbit.timeToPeriapsis, orbit.eccentricity, orbit.semiMajorAxis
orbit.isClosed, orbit.hitsGround                               // Bool
orbit.periapsisPoint, orbit.apoapsisPoint                      // Vec2, and Vec2? (nil on an escape path)
orbit.points(128) -> [Vec2]                                    // to draw it. Optional maxRadius:
Flight.Orbit.circularSpeed(around: planet, height: 100) -> Float
Flight.Orbit.transfer(around: planet, fromHeight: 100, toHeight: 300)   // .firstBurn .secondBurn .duration .deltaV

// What a point or a body feels
world.flight.gravity(at: p) -> Vec2
world.flight.altitude(at: p) -> Float
world.flight.up(at: p) -> Vec2
world.flight.airDensity(at: p) -> Float
world.flight.nearestPlanet(to: p) -> Flight.Planet?
world.flight.forces(on: plane)                                 // .gravity .drag .lift .thrust .total, in newtons, for arrows

// Where a thrown thing will go, without touching the world
var query = PathQuery(position: Vec2(0, 1), velocity: Vec2(15, 15))
query.mass = world.mass(ball)                                  // only matters with drag
query.dragArea = world.flight.dragArea(of: ball)
query.dt = 1 / 60                                              // the dt you step with. Also .duration (5 s), .gravityScale, .stopsAtShapes, .mask
let path = world.predictPath(query) -> PredictedPath           // .points (each .time .position .velocity), .hit (RayHit?), .apex()
world.predictPath(query, spin: Flight.Spin(radius: 0.11, rate: 30)) -> PredictedPath   // with spin lift. Optional inertia:
```

- Set thrust and controls with these calls. Do not work out lift or drag yourself and pass it to `applyForce`: a force that is a whole step old makes light bodies explode.
- Speeds stop at 1,000 m/s, so keep planets small: a few hundred meters in radius.
- Spin is limited to an eighth of a turn per substep: 188 rad/s at 1/60 s, 377 rad/s at 1/120 s.
- A handle whose body does not exist, or whose numbers make no sense, is not valid and does nothing.

### Queries, events and drawing

```swift
world.rayCast(from: Vec2(0, 5), to: Vec2(0, -5)) -> RayHit?     // .shape .point .normal .fraction (0 at the start, 1 at the end). Optional mask:
world.query(AABB(lower: Vec2(-1, -1), upper: Vec2(1, 1))) { shape in return true }   // return false to stop
world.body(at: Vec2(0, 1), radius: 0.2) -> BodyID?             // the topmost dynamic body under a finger
world.explode(at: Vec2(0, 0), radius: 3, impulsePerMeter: 10)

for event in world.contactEvents { }
// event.kind            .begin .end .hit .sensorBegin .sensorEnd
// event.shapeA, event.shapeB
// event.point, event.normal    for .begin and .hit
// event.speed                  approach speed in m/s, for .hit

world.forEachShape { shape in }          // .id .body .bodyType .geometry .transform .isAwake .isSensor .userData
world.forEachJoint { joint, info in }    // info is a JointInfo
world.forEachContact { contact in }      // .shapeA .shapeB .bodyA .bodyB .manifold (.normal, .count, [i].point, [i].normalImpulse)
world.forEachTreeBox { box, depth, isLeaf in }
```

### Save and restore

```swift
let saved = world.snapshot()                 // WorldSnapshot: everything about the world at this moment
world.restore(saved)                         // in the same world or another one. It then goes on exactly as it did

let file = saved.bytes                       // [UInt8], for a file: Data(saved.bytes)
if let read = WorldSnapshot(bytes: file) { world.restore(read) }   // also takes Data. nil: damaged, or another format of the engine
saved == world.snapshot()                    // equal when the two worlds are the same, bit for bit
```

- `BodyID`, `ShapeID`, `JointID`, `Flight.WingID`, `Flight.PropellerID`, `Flight.ThrusterID`, `Rope`, `Bridge`, `Ragdoll` and `Car` are `Codable`. Save the ones your game keeps, next to the bytes: they are valid in the restored world.
- After a restore, forget the ids of things you added after the snapshot was taken. New things may get the same ids.
- Settings such as `gravity`, `substeps` and `world.flight.air` are saved too. `world.multithreaded` and `world.stats` are not.
- For undo or rewind, keep an array of snapshots. Ten a second are enough for most games. They are not small: a few hundred kilobytes for a few hundred bodies.
- Always handle nil by starting the level afresh, and keep scores and progress outside the snapshot, because an update of the engine may not read old bytes. Open only files that your own app wrote.

### Step recorder

```swift
let trace = StepTrace()
world.step(1 / 60, trace: trace)         // recording costs time, so only do it when stepping by hand
for frame in trace.frames {              // one frame after each phase of the step
    frame.phase.title                    // "Broad phase", "Substep 1: solve", ...
    frame.phase.explanation              // one or two plain sentences
    frame.phase.substep                  // Int?, counted from 0
    frame.bodies                         // each has .id .transform .center .linearVelocity .angularVelocity
    frame.contacts                       // [ContactInfo]
}
```

### Math

```swift
Vec2(3, 4)                     // SIMD2<Float>: .x .y .zero, and + - * / as usual
v.length, v.lengthSquared, v.normalized, v.leftPerp, v.rightPerp
v.dot(w) -> Float, v.cross(w) -> Float

Rot(0.5)                       // a rotation by an angle in radians: .angle .rotate(v) .unrotate(v)
Transform(p: Vec2(1, 2), q: Rot(0.5))   // .p .q .apply(local) -> world, .unapply(world) -> local
AABB(lower: Vec2(0, 0), upper: Vec2(2, 2))   // .center .extents .contains(point) .overlaps(box)
```

### Timing the engine

This is a second library in the same package, `ImpulseKitBenchmarks`. Add that product to the target and `import ImpulseKitBenchmarks`. Nothing else needs it.

```swift
BenchmarkScene.allCases        // .pyramid .tumbler .bigTumbler .liquid .ragdolls, each with .title and .detail
scene.makeWorld() -> World     // the scene, ready to step. Sleeping is off in all of them

BenchmarkRun(scene: .tumbler, hertz: 60, substeps: 4)      // hertz and substeps are optional: 60 and 4
run.label                      // "60 Hz, 4 substeps"
run.frameMilliseconds          // 16.7 at 60 Hz

Benchmark.standardRuns         // [BenchmarkRun]: every scene at 60 Hz, at 120 Hz, and at 120 Hz with 2 substeps
Benchmark.run(run) -> BenchmarkResult      // blocks for a few seconds. Optional multithreaded:, warmUp:, seconds:
Benchmark.report(results, device: "iPhone 17") -> String   // plain text with aligned columns
Benchmark.isOptimizedBuild     // false in a Debug build, whose numbers mean nothing

result.run, result.steps, result.multithreaded
result.mean                    // StepStats: mean milliseconds per step, .total and by phase
result.worst                   // the slowest step, in milliseconds
result.frameShare              // mean.total as a share of one frame: 0.25 is a quarter
```

Call `Benchmark.run` off the main thread, and time a Release build only.

## Recipes

Each of these was compiled and run against version 0.1. Version 0.2 only added to that API.

### Fixed time step

```swift
@MainActor final class Simulation {
    let world = World()
    private let dt: Float = 1 / 60
    private var unspent: Float = 0

    /// Call once per frame with the seconds since the last frame.
    func advance(by elapsed: Float) {
        unspent += min(elapsed, 0.25)            // after a long pause, do not try to catch up
        while unspent >= dt {
            world.step(dt)
            unspent -= dt
        }
    }
}
```

### Draw every shape

```swift
world.forEachShape { shape in
    let g = shape.geometry
    let points = (0..<Int(g.count)).map { shape.transform.apply(g.point($0)) }   // world points
    switch points.count {
    case 1: break     // a circle of radius g.radius around points[0]
    case 2: break     // a line from points[0] to points[1], g.radius thick on each side
    default: break    // a polygon through points. Its real edge is g.radius outside them
    }
}
```

To the screen, with `scale` points per meter and the world's origin at `origin`:
`CGPoint(x: origin.x + CGFloat(p.x) * scale, y: origin.y - CGFloat(p.y) * scale)`. The minus flips y.

### Drag a body with a finger

```swift
var dragJoint: JointID?

// Touch down, at a world point
if let body = world.body(at: touch, radius: 0.2) {
    dragJoint = world.addJoint(.drag(world, ground: ground, body, at: touch, maxForce: 500 * world.mass(body)))
}
// Touch moved
if let dragJoint { world.setTarget(dragJoint, touch) }
// Touch up
if let dragJoint { world.removeJoint(dragJoint) }
dragJoint = nil
```

`ground` is any fixed body.

### Water with something floating

```swift
let tank = world.addBody(BodyDef(type: .fixed))
world.addShape(tank, .segment(from: Vec2(0, 0), to: Vec2(2, 0)))      // floor
world.addShape(tank, .segment(from: Vec2(0, 3), to: Vec2(0, 0)))      // left wall
world.addShape(tank, .segment(from: Vec2(2, 0), to: Vec2(2, 3)))      // right wall

world.fluid.config.spacing = 0.08
world.fluid.fill(AABB(lower: Vec2(0, 0), upper: Vec2(2, 1)))

let cork = world.addBody(BodyDef(position: Vec2(1, 1.5)))
world.addShape(cork, .circle(radius: 0.15), ShapeDef(density: 0.3))   // lighter than the liquid, so it floats

// After each step:
for p in world.fluid.positions { /* draw a dot at p */ }
```

### React to hits, and a sensor

```swift
var zoneDef = ShapeDef()
zoneDef.isSensor = true
world.addShape(zone, .box(width: 2, height: 1), zoneDef)

world.step(1 / 60)
for event in world.contactEvents {
    switch event.kind {
    case .hit:
        let a = world.body(of: event.shapeA), b = world.body(of: event.shapeB)
        // event.speed is how fast they met, in m/s: use it for the volume of a sound
    case .sensorBegin: break      // something entered the zone
    case .sensorEnd: break        // it left
    case .begin, .end: break      // every touch that started or ended
    }
}
```

### A moving platform

```swift
let platform = world.addBody(BodyDef(type: .kinematic, position: Vec2(0, 2)))
world.addShape(platform, .box(width: 2, height: 0.2))
world.setLinearVelocity(platform, Vec2(1, 0))      // 1 m/s to the right, carrying what stands on it
```

### One body with several shapes

```swift
let corner = world.addBody(BodyDef(position: Vec2(0, 2)))
world.addShape(corner, .box(width: 1, height: 0.2))                             // the foot of an L
world.addShape(corner, .box(width: 0.2, height: 1, center: Vec2(-0.4, 0.6)))    // its upright
```

## Mistakes to avoid

- Writing `body.position`, `world.createBody` or `SKPhysicsBody`. Bodies are ids: `world.addBody(BodyDef(...))`, then `world.transform(id).p`.
- Passing `CGPoint`, `CGFloat` or `Double`. The engine takes `Vec2` and `Float`.
- Making a box 100 wide because it is 100 points on screen. That box is 100 m wide and will behave badly. Divide by your drawing scale.
- Setting gravity to `Vec2(0, 9.81)`. Up is positive, so that makes things fall upward.
- Stepping with the real time since the last frame. Use one constant `dt`.
- Moving a platform with `setTransform` every frame. Things on it will not be carried. Make it `.kinematic` and set its velocity.
- Expecting `polygon` to keep a concave outline. It returns the convex hull.
- Keeping `world.fluid.positions` across a step.
- Calling into one world from two threads.

## For your own project

If your app uses ImpulseKit, paste these lines into your project's `AGENTS.md`, `CLAUDE.md` or whichever rules file your coding tool reads:

```
This project uses ImpulseKit, a 2D physics engine in Swift.
Before writing ImpulseKit code, read its agent guide and use only names that appear there:
https://raw.githubusercontent.com/samtronxindia/impulsekit/main/AGENTS.md
Releases after 0.1.0 also carry that file in the package checkout: .build/checkouts/impulsekit/AGENTS.md,
or in Xcode under DerivedData/<project>/SourcePackages/checkouts/impulsekit/AGENTS.md.
```

## Working in this repository

- Build and test with `swift test`, or open the folder in Xcode and press Command-U.
- The engine is in `Sources/ImpulseKit`, and the README has a map of its files. Its tests are in `Tests/ImpulseKitTests`. The examples in `Examples` are a test target too.
- `Benchmarks` is the library `ImpulseKitBenchmarks`, with its tests in `Tests/ImpulseKitBenchmarksTests`. `Samples/SwiftUI` is an Xcode project that uses the package from two folders up. It is not part of the package.
- The package has no dependencies.
- The tests check the physics against theory where there is a formula for it.
