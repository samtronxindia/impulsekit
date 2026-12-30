/// One touching contact, ready for the solver: only what its inner loop needs, in one flat buffer.
struct ContactConstraint {
    var bodyA: Int32
    var bodyB: Int32
    var invMassA: Float
    var invInertiaA: Float
    var invMassB: Float
    var invInertiaB: Float
    var normal: Vec2
    var friction: Float
    var restitution: Float
    var softness: Softness
    /// Index into `ContactStore.all`, for handing the impulses back.
    var contact: Int32
    var pointCount: Int32
    /// How often each visit repeats the normal rows. More than once for violent hits.
    var passes: Int32
}

/// One contact point. A constraint's points follow each other in a second flat buffer.
struct ContactConstraintPoint {
    var anchorA: Vec2
    var anchorB: Vec2
    /// Separation at the start of the step, less the part that depends on the anchors. Adding
    /// the current anchors' motion along the normal gives the current separation.
    var baseSeparation: Float
    /// Normal impulse carried over from the last step: what the contact bears at rest.
    var restImpulse: Float
    var normalImpulse: Float
    var tangentImpulse: Float
    var maxNormalImpulse: Float
    /// Effective mass: impulse needed per m/s of change along the normal or the tangent.
    var normalMass: Float
    var tangentMass: Float
    /// Approach velocity before the step, for restitution.
    var normalVelocity: Float
}

/// Stops bodies from passing through each other, with friction and bounce.
///
/// *Sequential impulses*: visit the contacts one by one, each time applying exactly the impulse
/// that fixes that contact, and repeat. Each fix disturbs its neighbours, but the passes converge.
/// Last step's impulses are the first guess (*warm starting*), and since they barely change in a
/// resting pile, stacks of many layers stand still with only a few passes per step.
final class ContactSolver {
    let constraints = Buffer<ContactConstraint>(capacity: 256)
    let points = Buffer<ContactConstraintPoint>(capacity: 512)
    /// Extra relax passes per substep in this step, because something landed hard. See `prepare`.
    private(set) var impactPasses = 0
    /// Contact visits that extra passes may add per substep, so that a big scene never pays more.
    static let impactBudget = 2400

    /// Copies all touching contacts into flat buffers and works out what stays constant in the step.
    func prepare(_ contacts: ContactStore, _ bodies: UnsafeMutablePointer<Body>, _ ctx: StepContext) {
        constraints.removeAll()
        points.removeAll()
        constraints.reserve(contacts.awake.count)
        points.reserve(2 * contacts.awake.count)
        let all = contacts.all.ptr
        var hardestHit: Float = 0, hasPile = false
        for i in 0..<contacts.awake.count {
            let index = contacts.awake[i]
            let c = all + Int(index)
            let count = Int(c.pointee.manifold.count)
            if count == 0 || c.pointee.isSensor { continue }
            let a = bodies + Int(c.pointee.bodyA), b = bodies + Int(c.pointee.bodyB)
            let mA = a.pointee.invMass, iA = a.pointee.invInertia
            let mB = b.pointee.invMass, iB = b.pointee.invInertia
            let n = c.pointee.manifold.normal, t = n.cross(1)
            constraints.append(ContactConstraint(
                bodyA: c.pointee.bodyA, bodyB: c.pointee.bodyB,
                invMassA: mA, invInertiaA: iA, invMassB: mB, invInertiaB: iB,
                normal: n, friction: c.pointee.friction, restitution: c.pointee.restitution,
                softness: mA == 0 || mB == 0 ? ctx.staticSoftness : ctx.contactSoftness,
                contact: index, pointCount: Int32(count), passes: 1))
            var approach: Float = 0
            for k in 0..<count {
                let p = k == 0 ? c.pointee.manifold.p0 : c.pointee.manifold.p1
                let rA = p.anchorA, rB = p.anchorB
                let rnA = rA.cross(n), rnB = rB.cross(n), rtA = rA.cross(t), rtB = rB.cross(t)
                let kn = mA + mB + iA * rnA * rnA + iB * rnB * rnB
                let kt = mA + mB + iA * rtA * rtA + iB * rtB * rtB
                let normalVelocity = (b.pointee.velocity(atOffset: rB) - a.pointee.velocity(atOffset: rA)).dot(n)
                approach = max(approach, -normalVelocity)
                points.append(ContactConstraintPoint(
                    anchorA: rA, anchorB: rB,
                    baseSeparation: p.separation - (rB - rA).dot(n),
                    restImpulse: ctx.warmStarting ? p.normalImpulse : 0,
                    normalImpulse: ctx.warmStarting ? p.normalImpulse : 0,
                    tangentImpulse: ctx.warmStarting ? p.tangentImpulse : 0,
                    maxNormalImpulse: 0,
                    normalMass: kn > 0 ? 1 / kn : 0, tangentMass: kt > 0 ? 1 / kt : 0,
                    normalVelocity: normalVelocity))
            }
            hardestHit = max(hardestHit, approach)
            if mA > 0 && mB > 0 { hasPile = true }
            // Stopping one end of a rod speeds up the other. When the leftover error of a single pass
            // could carry that end through a wall, solve the pair of points to convergence.
            if count > 1 && approach > 5 { constraints[constraints.count - 1].passes = 8 }
        }
        // A blow has to travel through a whole stack within one step. Warm starting cannot help, as
        // the last step knew nothing of it, and what a single pass leaves over looks like bounce.
        let affordable = ContactSolver.impactBudget / max(1, constraints.count)
        impactPasses = hasPile && hardestHit > 2 ? min(8, affordable) : 0
    }

    /// How much of an impulse that grew during this step is passed on to the next substep.
    ///
    /// Weight presses all the time, but the blow of a landing comes once. Repeating the blow in
    /// each substep would throw dropped stacks back into the air; repeating none of it would make
    /// heavy loads sink in.
    static let impactCarryOver: Float = 0.25

    /// Applies the impulses found last time, before solving for the difference.
    func warmStart(_ bodies: UnsafeMutablePointer<Body>) {
        var p = points.ptr
        let first = constraints.ptr
        for i in 0..<constraints.count {
            let c = first + i
            let a = bodies + Int(c.pointee.bodyA), b = bodies + Int(c.pointee.bodyB)
            let n = c.pointee.normal, t = n.cross(1)
            var sum = Vec2.zero, spinA: Float = 0, spinB: Float = 0
            for _ in 0..<c.pointee.pointCount {
                p.pointee.normalImpulse = min(p.pointee.normalImpulse, p.pointee.restImpulse + ContactSolver.impactCarryOver * p.pointee.normalImpulse)
                let impulse = p.pointee.normalImpulse * n + p.pointee.tangentImpulse * t
                sum += impulse
                spinA += p.pointee.anchorA.cross(impulse)
                spinB += p.pointee.anchorB.cross(impulse)
                p += 1
            }
            a.pointee.linearVelocity -= c.pointee.invMassA * sum
            a.pointee.angularVelocity -= c.pointee.invInertiaA * spinA
            b.pointee.linearVelocity += c.pointee.invMassB * sum
            b.pointee.angularVelocity += c.pointee.invInertiaB * spinB
        }
    }

    /// One pass over all contacts.
    ///
    /// With bias, overlap is pushed out like a stiff, heavily damped spring (*soft constraint*).
    /// That also gives the bodies some separating velocity, which would look like bounce, so
    /// after positions have moved the *relax* pass without bias takes it out again. It visits the
    /// contacts in reverse, so that corrections travel up a stack as well as down.
    func solve(_ bodies: UnsafeMutablePointer<Body>, _ ctx: StepContext, useBias: Bool) {
        let invH = ctx.invH
        var c = useBias ? constraints.ptr : constraints.ptr + constraints.count - 1
        var group = useBias ? points.ptr : points.ptr + points.count
        for _ in 0..<constraints.count {
            let count = Int(c.pointee.pointCount)
            if !useBias { group -= count }
            let a = bodies + Int(c.pointee.bodyA), b = bodies + Int(c.pointee.bodyB)
            let mA = c.pointee.invMassA, iA = c.pointee.invInertiaA
            let mB = c.pointee.invMassB, iB = c.pointee.invInertiaB
            let n = c.pointee.normal, t = n.cross(1)
            var vA = a.pointee.linearVelocity, wA = a.pointee.angularVelocity
            var vB = b.pointee.linearVelocity, wB = b.pointee.angularVelocity
            let motion = (b.pointee.deltaPosition - a.pointee.deltaPosition).dot(n)
            let qA = a.pointee.deltaRotation, qB = b.pointee.deltaRotation
            var p = group
            let end = group + count

            // Friction first, so that the normal rows have the last word: overlap is worse than slip.
            // Coulomb's law: the tangential impulse is at most μ times the normal one.
            var q = group
            while q < end {
                let rA = q.pointee.anchorA, rB = q.pointee.anchorB
                let slip = (vB + cross(wB, rB) - vA - cross(wA, rA)).dot(t)
                let limit = c.pointee.friction * q.pointee.normalImpulse
                let old = q.pointee.tangentImpulse
                let new = max(-limit, min(limit, old - q.pointee.tangentMass * slip))
                q.pointee.tangentImpulse = new
                let impulse = (new - old) * t
                vA -= mA * impulse; wA -= iA * rA.cross(impulse)
                vB += mB * impulse; wB += iB * rB.cross(impulse)
                q += 1
            }

            // Non-penetration.
            for _ in 0..<c.pointee.passes {
                p = group
                while p < end {
                    let rA = p.pointee.anchorA, rB = p.pointee.anchorB
                    let separation = p.pointee.baseSeparation + motion + (qB.rotate(rB) - qA.rotate(rA)).dot(n)
                    var bias: Float = 0, massScale: Float = 1, impulseScale: Float = 0
                    if separation > 0 {
                        // Speculative: not touching yet, so allow just enough speed to close the gap.
                        bias = separation * invH
                    } else if useBias {
                        bias = max(c.pointee.softness.biasRate * separation, -K.maxPushOutSpeed)
                        massScale = c.pointee.softness.massScale
                        impulseScale = c.pointee.softness.impulseScale
                    }
                    let speed = (vB + cross(wB, rB) - vA - cross(wA, rA)).dot(n)
                    let old = p.pointee.normalImpulse
                    // Clamp the total, not the change: a later pass may take back what an earlier one gave.
                    let new = max(0, old - p.pointee.normalMass * massScale * (speed + bias) - impulseScale * old)
                    p.pointee.normalImpulse = new
                    p.pointee.maxNormalImpulse = max(p.pointee.maxNormalImpulse, new)
                    let impulse = (new - old) * n
                    vA -= mA * impulse; wA -= iA * rA.cross(impulse)
                    vB += mB * impulse; wB += iB * rB.cross(impulse)
                    p += 1
                }
            }
            a.pointee.linearVelocity = vA; a.pointee.angularVelocity = wA
            b.pointee.linearVelocity = vB; b.pointee.angularVelocity = wB
            if useBias { group += count; c += 1 } else { c -= 1 }
        }
    }

    /// Newton's law of restitution: leave at `restitution` times the approach speed.
    ///
    /// Once, after all substeps, so that bounce does not disturb the solve. Skips slow contacts,
    /// which would otherwise jitter forever, and speculative ones that never met.
    func applyRestitution(_ bodies: UnsafeMutablePointer<Body>, threshold: Float) {
        var p = points.ptr
        for i in 0..<constraints.count {
            let c = constraints.ptr + i
            let end = p + Int(c.pointee.pointCount)
            defer { p = end }
            if c.pointee.restitution == 0 { continue }
            let a = bodies + Int(c.pointee.bodyA), b = bodies + Int(c.pointee.bodyB)
            let n = c.pointee.normal
            while p < end {
                defer { p += 1 }
                if p.pointee.normalVelocity > -threshold || p.pointee.maxNormalImpulse == 0 { continue }
                let speed = (b.pointee.velocity(atOffset: p.pointee.anchorB) - a.pointee.velocity(atOffset: p.pointee.anchorA)).dot(n)
                let old = p.pointee.normalImpulse
                let new = max(0, old - p.pointee.normalMass * (speed + c.pointee.restitution * p.pointee.normalVelocity))
                p.pointee.normalImpulse = new
                p.pointee.maxNormalImpulse = max(p.pointee.maxNormalImpulse, new)
                a.pointee.applyImpulse(-(new - old) * n, atOffset: p.pointee.anchorA)
                b.pointee.applyImpulse((new - old) * n, atOffset: p.pointee.anchorB)
            }
        }
    }

    /// Hands the impulses back to the contacts, for the next step's warm start and for events.
    func storeImpulses(_ contacts: ContactStore) {
        var p = points.ptr
        let all = contacts.all.ptr
        for i in 0..<constraints.count {
            let m = all + Int(constraints[i].contact)
            store(p.pointee, in: &m.pointee.manifold.p0)
            if constraints[i].pointCount > 1 { store(p[1], in: &m.pointee.manifold.p1) }
            p += Int(constraints[i].pointCount)
        }
    }

    @inline(__always) private func store(_ p: ContactConstraintPoint, in m: inout ManifoldPoint) {
        m.normalImpulse = p.normalImpulse
        m.tangentImpulse = p.tangentImpulse
        m.maxNormalImpulse = p.maxNormalImpulse
        m.normalVelocity = p.normalVelocity
    }
}
