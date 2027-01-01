/// The air that bodies fly through. A vacuum by default, so a world that never sets it steps exactly as before.
public struct Air: Sendable, Equatable {
    /// kg/m³ at altitude zero. 0 is a vacuum; Earth at sea level has 1.225.
    public var density: Float
    /// The height over which the air thins to 1/e (37%), in meters. 0 keeps the density the same
    /// at every height. Earth: about 8,500.
    public var scaleHeight: Float
    /// Steady wind in m/s, in world axes.
    public var wind: Vec2

    public init(density: Float = 0, scaleHeight: Float = 0, wind: Vec2 = .zero) {
        self.density = density; self.scaleHeight = scaleHeight; self.wind = wind
    }

    public static let vacuum = Air()
    /// Sea-level air, the same at every height.
    public static let earth = Air(density: 1.225)

    /// kg/m³ at a height above the ground. Below the ground it is as dense as on it.
    public func density(atAltitude h: Float) -> Float {
        guard density > 0 else { return 0 }
        guard scaleHeight > 0 else { return density }
        return density * _exp(-max(h, 0) / scaleHeight)
    }
}

/// One time step of air drag on a point: F = −½ρ·CdA·|u|·u, where u is the velocity through the air.
///
/// Solved implicitly: the drag is worked out from the speed at the *end* of the step. So it can slow
/// a body to the wind's velocity but never push it past, whatever the step and however light the
/// body. The explicit form (drag from the speed at the start) throws a feather backwards.
///
/// Everything that drags uses this one function, so that a predicted path and the real flight agree.
/// - Parameters:
///   - v: velocity over the ground, m/s.
///   - wind: velocity of the air, m/s.
///   - k: ½ρ·CdA / m, in 1/m. Terminal speed in still air is √(g/k).
///   - h: the step, in seconds.
/// - Returns: the velocity after the step.
@inlinable public func airDragged(_ v: Vec2, wind: Vec2, k: Float, h: Float) -> Vec2 {
    let u = v - wind, s = u.length
    guard k > 0, h > 0, s > 1e-9 else { return v }
    // New speed s' solves s' = s − h·k·s'²: the positive root, written so that it does not cancel.
    let after = 2 * s / (1 + (1 + 4 * h * k * s).squareRoot())
    return wind + u * (after / s)
}
