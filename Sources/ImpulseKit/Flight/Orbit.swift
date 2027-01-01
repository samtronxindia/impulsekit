// The math of orbits: from where a thing is and how fast it moves to the whole path it will follow.
//
// Newton's surprise was that a position and a velocity settle everything. Coasting near a
// planet, two numbers never change: the energy (speed trades against height) and the angular
// momentum (sideways speed trades against distance). Those two fix the shape of the path: an
// ellipse with the planet's center in one focus, or, with enough energy, an open curve that never
// comes back.

extension Flight {
    /// The path a coasting body follows around a planet, in empty space. Written `Flight.Orbit` from
    /// outside.
    ///
    ///     let orbit = Flight.Orbit(around: planet, position: p, velocity: v)
    ///     orbit.periapsisHeight   // its lowest point, meters above the ground
    ///
    /// Distances called *radius* are measured from the planet's center, *heights* from the ground.
    /// Air, thrust and other planets are not part of it: it tells where the body would go from now
    /// on without them.
    public struct Orbit: Sendable, Equatable {
        public let planet: Planet
        /// Where the body is now and how it moves, relative to the planet's center.
        public let position: Vec2
        public let velocity: Vec2

        /// ε = v²/2 − μ/r, in J/kg: energy per kilogram. Zero is just enough to get away for good, and
        /// below zero the planet keeps the body.
        public let energy: Float
        /// r × v, in m²/s: per kilogram. Positive goes round counterclockwise.
        public let angularMomentum: Float
        /// Points from the planet's center to the lowest point. Its length is the eccentricity.
        private let eccentricityVector: Vec2

        /// - Parameters:
        ///   - position: in the world, meters.
        ///   - velocity: m/s.
        public init(around planet: Planet, position: Vec2, velocity: Vec2) {
            let r = position - planet.center, distance = max(r.length, 0.001), mu = max(planet.mu, 1e-6)
            self.planet = planet
            self.position = r
            self.velocity = velocity
            energy = 0.5 * velocity.lengthSquared - mu / distance
            angularMomentum = r.cross(velocity)
            eccentricityVector = ((velocity.lengthSquared - mu / distance) * r - r.dot(velocity) * velocity) / mu
        }

        // MARK: Its shape

        private var mu: Float { max(planet.mu, 1e-6) }

        /// 0 is a circle, below 1 an ellipse, 1 and above a path that never comes back. A body that
        /// goes straight up has 1 as well, whatever its speed.
        public var eccentricity: Float { eccentricityVector.length }
        /// Whether the body goes round and round. If not, it leaves for good.
        public var isClosed: Bool { energy < 0 }
        /// Half the length of the ellipse, −μ/2ε, in meters. Infinite when the orbit is open.
        public var semiMajorAxis: Float { isClosed ? -mu / (2 * energy) : .infinity }
        /// h²/μ, in meters: the distance from the planet's center a quarter turn after the lowest point.
        private var parameter: Float { angularMomentum * angularMomentum / mu }

        /// Unit vector from the planet's center to the lowest point. A circle has no lowest point,
        /// and then it points to where the body is.
        public var periapsisDirection: Vec2 {
            eccentricity > 1e-5 ? eccentricityVector.normalized : position.normalized
        }

        /// The lowest point's distance from the planet's center, meters.
        public var periapsis: Float { parameter / (1 + eccentricity) }
        /// The highest point's distance from the planet's center, meters. Infinite when the orbit is open.
        public var apoapsis: Float { isClosed ? max(2 * semiMajorAxis - periapsis, periapsis) : .infinity }
        /// The lowest point's height above the ground, meters. Negative when the path dips into the planet.
        public var periapsisHeight: Float { periapsis - planet.radius }
        /// The highest point's height above the ground, meters. Infinite when the orbit is open.
        public var apoapsisHeight: Float { apoapsis - planet.radius }
        /// Where the lowest point is, in the world.
        public var periapsisPoint: Vec2 { planet.center + periapsis * periapsisDirection }
        /// Where the highest point is, in the world. Nil when the orbit is open.
        public var apoapsisPoint: Vec2? { isClosed ? planet.center - apoapsis * periapsisDirection : nil }

        /// Whether the body will run into the ground if nothing changes.
        public var hitsGround: Bool {
            guard periapsis < planet.radius else { return false }
            // On an open path the low point is met once. Moving away from it, it lies in the past.
            return isClosed || position.dot(velocity) < 0
        }

        // MARK: Time

        /// Seconds for once around, 2π·√(a³/μ): Kepler's third law. Only the length of the
        /// ellipse counts, not how thin it is. Infinite when the orbit is open.
        public var period: Float {
            let a = semiMajorAxis
            return isClosed ? 2 * .pi * a * (a / mu).squareRoot() : .infinity
        }

        /// Seconds until the highest point. Infinite when the orbit is open.
        public var timeToApoapsis: Float { time(untilMeanAnomaly: .pi) }
        /// Seconds until the lowest point, on a closed orbit. Infinite when the orbit is open.
        public var timeToPeriapsis: Float { time(untilMeanAnomaly: 2 * .pi) }

        /// Kepler's equation M = E − e·sin E turns the angle around the ellipse, E, into M, which
        /// grows evenly with time: 0 at the lowest point, π at the highest, 2π for a whole period.
        private func time(untilMeanAnomaly goal: Float) -> Float {
            guard isClosed, period.isFinite else { return .infinity }
            // e·sin E and e·cos E follow from the position and velocity, without knowing where the
            // lowest point is.
            let a = semiMajorAxis, eSin = position.dot(velocity) / (mu * a).squareRoot(), eCos = 1 - position.length / a
            let mean = _atan2(eSin, eCos) - eSin
            var left = goal - mean
            while left < 0 { left += 2 * .pi }
            while left >= 2 * .pi { left -= 2 * .pi }
            return left / (2 * .pi) * period
        }

        // MARK: Drawing it

        /// Points along the path, in the world.
        ///
        /// A closed orbit gives the whole ellipse, from the lowest point round in the direction of
        /// motion and back to it. An open one gives the piece that lies ahead, out to `maxRadius`.
        /// - Parameters:
        ///   - count: how many points.
        ///   - maxRadius: how far from the planet's center to follow an open path. Nil is ten times the planet's radius.
        public func points(_ count: Int = 128, maxRadius: Float? = nil) -> [Vec2] {
            guard count > 1, position.x.isFinite, position.y.isFinite, velocity.x.isFinite, velocity.y.isFinite else { return [] }
            let toLow = periapsisDirection, turn: Float = angularMomentum < 0 ? -1 : 1
            let ahead = turn * toLow.leftPerp, e = eccentricity, last = Float(count - 1)
            if isClosed {
                // Measured from the ellipse's middle, which lies a·e from the planet's center.
                let a = semiMajorAxis, b = (a * parameter).squareRoot(), middle = planet.center - (a - periapsis) * toLow
                return (0..<count).map { i in
                    let angle = 2 * .pi * Float(i) / last
                    return middle + a * _cos(angle) * toLow + b * _sin(angle) * ahead
                }
            }
            let far = max(maxRadius ?? 10 * planet.radius, position.length), p = parameter
            // Straight up and away: a line.
            guard p > 1e-3 * position.length else {
                return (0..<count).map { planet.center + position.normalized * (position.length + (far - position.length) * Float($0) / last) }
            }
            // r = p / (1 + e·cos θ), from the angle now to the angle where r is `far`.
            let now = _atan2(position.dot(ahead), position.dot(toLow)), end = _acos((p / far - 1) / e)
            return (0..<count).map { i in
                let angle = now + (max(end, now) - now) * Float(i) / last
                let r = p / max(1 + e * _cos(angle), p / far)
                return planet.center + r * (_cos(angle) * toLow + _sin(angle) * ahead)
            }
        }

        // MARK: Circles, and going from one to another

        /// The speed for a circular orbit at a height above the ground, √(μ/r), m/s. Higher is slower.
        public static func circularSpeed(around planet: Planet, height: Float) -> Float {
            planet.circularSpeed(atRadius: planet.radius + height)
        }

        /// The cheapest way with two burns from one circular orbit to another (Walter Hohmann, 1925).
        ///
        /// The first burn, along the motion, stretches the circle into an ellipse that just touches the
        /// other circle on the far side. Half a turn later, at that point, the second burn rounds it off.
        /// - Parameters: heights of the two circles above the ground, meters.
        public static func transfer(around planet: Planet, fromHeight: Float, toHeight: Float) -> Transfer {
            let r1 = max(planet.radius + fromHeight, 0.001), r2 = max(planet.radius + toHeight, 0.001)
            let mu = max(planet.mu, 1e-6), a = 0.5 * (r1 + r2)
            // Speeds at the ends of the ellipse between them, from its energy: v² = μ·(2/r − 1/a).
            let v1 = (mu * r2 / (r1 * a)).squareRoot(), v2 = (mu * r1 / (r2 * a)).squareRoot()
            return Transfer(firstBurn: v1 - (mu / r1).squareRoot(), secondBurn: (mu / r2).squareRoot() - v2,
                            duration: .pi * a * (a / mu).squareRoot())
        }
    }

    /// The two burns that take a body from one circular orbit to another.
    public struct Transfer: Sendable, Equatable {
        /// Speed to add along the motion, m/s. Negative, on the way down, means against it.
        public var firstBurn: Float
        /// The same for the second burn, on arrival.
        public var secondBurn: Float
        /// Seconds from the first burn to the second: half a turn of the ellipse between them.
        public var duration: Float
        /// Both burns together, m/s: what it costs in fuel.
        public var deltaV: Float { abs(firstBurn) + abs(secondBurn) }
    }
}
