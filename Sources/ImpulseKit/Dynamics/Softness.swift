/// A constraint that behaves like a damped spring, solved implicitly so it is stable at any
/// stiffness ("soft step", as in Box2D v3 and Catto's "Solver2D").
///
/// Solve with: impulse = -mass·massScale·(Cdot + biasRate·C) - impulseScale·accumulated
struct Softness {
    var biasRate: Float
    var massScale: Float
    var impulseScale: Float
    static let rigid = Softness(biasRate: 0, massScale: 1, impulseScale: 0)

    init(biasRate: Float, massScale: Float, impulseScale: Float) {
        self.biasRate = biasRate; self.massScale = massScale; self.impulseScale = impulseScale
    }
    /// - Parameters: frequency in Hz; damping ratio (1 is critical); h is the substep in seconds.
    init(hertz: Float, dampingRatio z: Float, h: Float) {
        if hertz == 0 { self = Softness(biasRate: 0, massScale: 1, impulseScale: 0); return }
        let omega = 2 * Float.pi * hertz
        let a1 = 2 * z + h * omega
        let a2 = h * omega * a1
        let a3 = 1 / (1 + a2)
        self = Softness(biasRate: omega / a1, massScale: a2 * a3, impulseScale: a3)
    }
}

/// What every solver stage needs to know about the current step.
struct StepContext {
    var dt: Float
    var substeps: Int
    /// Substep length and its inverse.
    var h: Float
    var invH: Float
    var gravity: Vec2
    var warmStarting: Bool
    var contactSoftness: Softness
    /// Against fixed and kinematic bodies: stiffer.
    var staticSoftness: Softness
    var jointSoftness: Softness
    var multithreaded: Bool
}
