// The lift curve: how hard a wing pushes at each angle to the air.

extension Flight {
    /// The shape of a wing, as the numbers that matter for flight.
    ///
    /// The model, for an angle of attack α, with ε = α − `zeroLiftAngle`:
    ///
    /// 1. **Attached flow**, up to the stall. Lift rises in a straight line, C_L = a·ε, with the slope
    ///    a = 2π·AR/(AR + 2) per radian (thin-airfoil theory, corrected for a wing of finite span).
    ///    Over the last 3° the line rounds off, so that the peak lies exactly at `stallAngle`.
    ///    Drag is C_D = `profileDrag` + C_L²/(π·e·AR). The second part is the price of lift
    ///    (induced drag), and long thin wings pay less of it.
    /// 2. **Separated flow**, from 8° past the stall on. The wing is a flat plate in the wind:
    ///    C_L = sin 2α, C_D = `profileDrag` + 2·sin²α. This holds at every angle, backwards too.
    /// 3. In between, a smooth blend of the two: the stall. Lift collapses and drag jumps.
    ///
    /// Left out: the pitching moment of a cambered section, the shift of the point of lift in a
    /// stall, the delay with which a real stall sets in and heals, and the speed of sound.
    public struct Airfoil: Sendable, Equatable {
        /// Span² / area. A sailplane has 20 or more, a light plane 7, a paper plane under 2.
        public var aspectRatio: Float
        /// Angle of attack where lift peaks, radians. Usually 12° to 18°.
        public var stallAngle: Float
        /// Angle of attack without lift, radians. 0 for a symmetric section; a cambered one, which
        /// still lifts when it meets the air head on, has about −2° to −4°.
        public var zeroLiftAngle: Float
        /// C_D without lift: friction. About 0.007 for a clean wing, 0.03 for a sheet of paper.
        public var profileDrag: Float
        /// How close the span comes to ideal, e in the induced drag. 0.7 to 0.95.
        public var efficiency: Float

        public init(aspectRatio: Float = 7, stallAngle: Float = 0.27, zeroLiftAngle: Float = 0,
                    profileDrag: Float = 0.01, efficiency: Float = 0.8) {
            self.aspectRatio = aspectRatio; self.stallAngle = stallAngle; self.zeroLiftAngle = zeroLiftAngle
            self.profileDrag = profileDrag; self.efficiency = efficiency
        }

        /// The last part of the straight line that rounds off into the peak: 3°.
        static let rounding: Float = 0.0524
        /// How far past the peak the flow has fully let go: 8°.
        static let stallWidth: Float = 0.14
        /// The share of a control's shift that also moves the stall. See `limits`.
        static let stallShift: Float = 0.5

        /// The slope of the straight part, a = 2π·AR/(AR + 2), per radian.
        public var liftSlope: Float { 2 * .pi * aspectRatio / (aspectRatio + 2) }
        /// The most C_L the wing can give, reached at `stallAngle`. It sets the slowest speed that
        /// holds a weight W: √(2W / ρ·S·C_Lmax).
        public var maxLift: Float { peak(at: stallAngle - zeroLiftAngle) }

        /// What the air does to the wing at one angle of attack.
        public struct Coefficients: Sendable, Equatable {
            /// C_L: lift = C_L·½ρu²·S.
            public var lift: Float = 0
            /// C_D: drag = C_D·½ρu²·S.
            public var drag: Float = 0
            /// Whether the angle is past the peak of the lift curve, on either side.
            public var isStalled = false
        }

        /// C_L and C_D at an angle of attack in radians. Any angle will do.
        ///
        /// - Parameter shift: what a control surface adds to the angle, radians. See `Wing.shift`.
        public func coefficients(at alpha: Float, shift: Float = 0) -> Coefficients {
            guard alpha.isFinite, shift.isFinite else { return Coefficients() }
            let effective = Self.wrapped(alpha - zeroLiftAngle + shift), size = abs(effective)
            // A flap pushed down lifts the peak, but by less than it lifts the line, so the wing
            // then stalls at a smaller angle. The peak on the other side comes nearer by as much.
            let side: Float = effective < 0 ? -1 : 1
            let limit = max(stallAngle - zeroLiftAngle + side * Self.stallShift * shift, 1.5 * Self.rounding)

            // Attached: the line, rounded off to a peak, and level from there.
            let past = max(0, min(size - (limit - Self.rounding), Self.rounding))
            let attached = side * liftSlope * (min(size, limit) - past * past / (2 * Self.rounding))
            let attachedDrag = profileDrag + attached * attached / (.pi * efficiency * aspectRatio)

            var result = Coefficients(lift: attached, drag: attachedDrag, isStalled: size > limit)
            guard result.isStalled else { return result }
            // Separated: a flat plate, turned by the control as well.
            let plate = alpha + shift, s = _sin(plate)
            let t = min((size - limit) / Self.stallWidth, 1), blend = t * t * (3 - 2 * t)
            result.lift += blend * (2 * s * _cos(plate) - attached)
            result.drag += blend * (profileDrag + 2 * s * s - attachedDrag)
            return result
        }

        private func peak(at limit: Float) -> Float { liftSlope * (max(limit, 1.5 * Self.rounding) - Self.rounding / 2) }

        /// Brings numbers that no wing has back to where the formulas hold.
        var sane: Airfoil {
            func clean(_ x: Float, _ fallback: Float, _ range: ClosedRange<Float>) -> Float {
                x.isFinite ? min(max(x, range.lowerBound), range.upperBound) : fallback
            }
            return Airfoil(aspectRatio: clean(aspectRatio, 7, 0.1...100), stallAngle: clean(stallAngle, 0.27, 0.05...1),
                           zeroLiftAngle: clean(zeroLiftAngle, 0, -0.3...0.3), profileDrag: clean(profileDrag, 0.01, 0...2),
                           efficiency: clean(efficiency, 0.8, 0.1...1))
        }

        /// The same angle within ±π.
        static func wrapped(_ angle: Float) -> Float {
            let a = angle.remainder(dividingBy: 2 * .pi)
            return a.isFinite ? a : 0
        }
    }
}
