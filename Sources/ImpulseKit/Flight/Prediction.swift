/// One point of a predicted path.
public struct PathPoint: Sendable, Equatable {
    /// Seconds from the start.
    public var time: Float
    public var position: Vec2
    public var velocity: Vec2
}

/// What to predict: a point mass let go at a place with a velocity.
public struct PathQuery: Sendable {
    public var position: Vec2
    public var velocity: Vec2
    /// kg. Only matters with drag.
    public var mass: Float = 1
    /// Drag coefficient times frontal area, Cd·A, in m². 0 for no drag. A 22 cm ball: 0.47 × π·0.11² ≈ 0.018.
    public var dragArea: Float = 0
    public var gravityScale: Float = 1
    /// Seconds between points. Use the `dt` you step the world with, and the points fall where the body will be.
    public var dt: Float = 1 / 60
    /// How far ahead to look, seconds.
    public var duration: Float = 5
    /// End the path where it first meets a shape. Rays stand in for the body, so a wide body touches a little earlier.
    public var stopsAtShapes = true
    /// Which shapes can end the path: those whose category is in this mask.
    public var mask: UInt32 = .max

    public init(position: Vec2, velocity: Vec2) {
        self.position = position; self.velocity = velocity
    }
}

/// Where a thrown thing will go.
public struct PredictedPath: Sendable {
    /// The start, then one point per `dt`. When the path ends on a shape, the last point is where it touched.
    public var points: [PathPoint] = []
    /// What ended the path, or nil when it ran for the whole duration.
    public var hit: RayHit?

    /// The highest point, measured along `up`.
    public func apex(up: Vec2 = Vec2(0, 1)) -> PathPoint? {
        points.max { $0.position.dot(up) < $1.position.dot(up) }
    }
}

extension World {
    /// Predicts the flight of a point mass through this world's gravity, planets and air, without
    /// touching the world.
    ///
    /// It takes the same substeps in the same order as `step` does, so in a vacuum, or with drag
    /// from `Flight`, a body launched the same way passes through these points. It knows nothing of
    /// thrust, lift, spin, joints or other bodies' motion.
    public func predictPath(_ q: PathQuery) -> PredictedPath {
        var path = PredictedPath()
        guard q.dt > 0, q.dt.isFinite, q.duration > 0, !q.duration.isNaN, q.position.x.isFinite, q.position.y.isFinite,
              q.velocity.x.isFinite, q.velocity.y.isFinite else { return path }
        let n = max(1, substeps), h = q.dt / Float(n)
        // Limited before it becomes an integer: a huge duration must not overflow.
        let count = Int(min((q.duration / q.dt).rounded(.up), 20_000))
        let air = flight.air, planets = !flight.planets.isEmpty
        let dragPerDensity = q.mass > 0 ? 0.5 * q.dragArea / q.mass : 0
        var p = q.position, v = q.velocity
        path.points.reserveCapacity(count + 1)
        path.points.append(PathPoint(time: 0, position: p, velocity: v))
        for i in 1...count {
            let from = p
            for _ in 0..<n {
                if dragPerDensity > 0 && air.density > 0 {
                    v = airDragged(v, wind: air.wind, k: dragPerDensity * flight.airDensity(at: p), h: h)
                }
                var g = gravity
                if planets { g += flight.planetGravity(at: p) }
                v += h * q.gravityScale * g
                p += h * v
            }
            if q.stopsAtShapes, let hit = rayCast(from: from, to: p, mask: q.mask) {
                path.points.append(PathPoint(time: (Float(i - 1) + hit.fraction) * q.dt, position: hit.point, velocity: v))
                path.hit = hit
                break
            }
            path.points.append(PathPoint(time: Float(i) * q.dt, position: p, velocity: v))
        }
        return path
    }
}
