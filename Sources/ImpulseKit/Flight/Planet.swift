extension Flight {
    /// A round body that pulls everything toward its center, as a planet does. Written `Flight.Planet`
    /// from outside, so that an app is free to have a `Planet` of its own.
    ///
    /// Gravity only: give the planet a fixed body with a circle shape if things should land on it.
    /// The engine keeps numbers accurate to a few parts in ten million and limits speeds to 1,000 m/s,
    /// so use small worlds: a planet 600 m across with Earth's surface gravity has orbits of about
    /// 50 m/s that take a minute, and behaves in every other way like the real thing.
    public struct Planet: Sendable, Equatable {
        public var center: Vec2
        /// Meters, to the ground.
        public var radius: Float
        /// m/s² at the ground. Above it the pull falls with the square of the distance to the center.
        public var surfaceGravity: Float

        public init(center: Vec2 = .zero, radius: Float, surfaceGravity: Float = 9.81) {
            self.center = center; self.radius = max(radius, 0.001); self.surfaceGravity = surfaceGravity
        }

        /// μ = g·R², in m³/s²: the pull at distance r from the center is μ/r².
        public var mu: Float { surfaceGravity * radius * radius }

        /// Acceleration of free fall at a point, m/s². Inside the planet it shrinks in proportion to
        /// the distance from the center, as inside a uniform ball, so nothing blows up there.
        public func gravity(at p: Vec2) -> Vec2 {
            let d = center - p, r2 = d.lengthSquared
            if r2 >= radius * radius { return d * (mu / (r2 * r2.squareRoot())) }
            return d * (surfaceGravity / radius)
        }

        /// Height above the ground, negative inside.
        public func altitude(at p: Vec2) -> Float { (p - center).length - radius }

        /// The speed that keeps a circle at distance `r` from the center: √(μ/r).
        public func circularSpeed(atRadius r: Float) -> Float { (mu / max(r, 0.001)).squareRoot() }
        /// The least speed that never comes back from distance `r`: √(2μ/r).
        public func escapeSpeed(atRadius r: Float) -> Float { (2 * mu / max(r, 0.001)).squareRoot() }
        /// Seconds for one circular orbit at distance `r`: 2π·√(r³/μ).
        public func period(atRadius r: Float) -> Float { 2 * .pi * (r * r * r / mu).squareRoot() }
    }
}
