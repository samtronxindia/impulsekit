extension World {
    /// Advances the world by `dt` seconds. Call with a constant `dt`, such as 1/60.
    ///
    /// This is the "soft step" scheme (Erin Catto, Solver2D and Box2D v3). Collision detection
    /// runs once per step; the solver then runs in several short substeps, because halving the
    /// time step improves stiffness far more than doubling the number of solver passes.
    public func step(_ dt: Float, trace: StepTrace? = nil) {
        guard dt > 0 && dt.isFinite else { return }
        let t0 = nowMs()
        let ctx = makeContext(dt)
        isStepping = true
        defer { isStepping = false }
        beginStep()
        trace?.record(.start, self)

        // 1. Broad phase: which pairs of boxes overlap? Each new pair becomes a contact.
        createContacts()
        let t1 = nowMs()
        trace?.record(.broadPhase, self)

        // 2. Narrow phase: where exactly do they touch?
        updateContacts(dt)
        let t2 = nowMs()
        trace?.record(.narrowPhase, self)

        // 3. Work out everything that stays constant during the substeps.
        let b = bodies.ptr
        JointSolver.prepare(joints, b, ctx)
        solver.prepare(contacts, b, ctx)

        for i in 0..<ctx.substeps {
            // 4a. Forces change velocities.
            integrateVelocities(ctx)
            trace?.record(.integrateVelocities(substep: i), self)

            // 4b. Start from last time's impulses.
            JointSolver.warmStart(joints, b, ctx)
            solver.warmStart(b)
            trace?.record(.warmStart(substep: i), self)

            // 4c. Correct velocities so that joints hold and shapes do not overlap.
            JointSolver.solve(joints, b, ctx, useBias: true)
            solver.solve(b, ctx, useBias: true)
            for _ in 0..<solver.impactPasses / 2 { solver.solve(b, ctx, useBias: true) }
            record(.solve(substep: i), trace)

            // 4d. Velocities change positions. Using the *new* velocities (semi-implicit Euler)
            // is what keeps orbits and springs from gaining energy.
            integratePositions(ctx)
            trace?.record(.integratePositions(substep: i), self)

            // 4e. Take out the velocity that was only there to correct positions.
            JointSolver.solve(joints, b, ctx, useBias: false)
            solver.solve(b, ctx, useBias: false)
            for _ in 0..<solver.impactPasses { solver.solve(b, ctx, useBias: false) }
            record(.relax(substep: i), trace)
        }

        // 5. Bounce.
        solver.applyRestitution(b, threshold: restitutionThreshold)
        solver.storeImpulses(contacts)
        trace?.record(.restitution, self)

        // 6. Report touches, update boxes, break joints that carried too much.
        reportTouches()
        finalizeBodies()
        breakOverloadedJoints(ctx)
        let t3 = nowMs()

        // 7. Stop fast bodies at what they would have jumped through; let still islands sleep.
        solveContinuous()
        let t4 = nowMs()
        updateSleep(dt)
        trace?.record(.finalize, self)
        let t5 = nowMs()

        // 8. The liquid moves around the bodies and pushes them.
        fluid.step(self, ctx)
        if fluid.count > 0 { trace?.record(.fluid, self) }
        let t6 = nowMs()

        stats.broadPhase = t1 - t0
        stats.narrowPhase = t2 - t1
        stats.solver = t3 - t2 + (t5 - t4)
        stats.continuous = t4 - t3
        stats.fluid = t6 - t5
        stats.total = t6 - t0
        countObjects()
    }

    private func makeContext(_ dt: Float) -> StepContext {
        let n = max(1, substeps)
        let h = dt / Float(n), invH = Float(n) / dt
        // A spring cannot be stiffer than the substep can resolve.
        let hertz = min(30, 0.25 * invH)
        return StepContext(
            dt: dt, substeps: n, h: h, invH: invH, gravity: gravity, warmStarting: warmStarting,
            contactSoftness: Softness(hertz: hertz, dampingRatio: 10, h: h),
            staticSoftness: Softness(hertz: 2 * hertz, dampingRatio: 10, h: h),
            // As stiff as the substeps can resolve: doubling them makes joints four times stiffer.
            jointSoftness: Softness(hertz: 0.25 * invH, dampingRatio: 2, h: h),
            multithreaded: multithreaded)
    }

    private func beginStep() {
        brokenJoints.removeAll(keepingCapacity: true)
        // Touches that ended because something was removed since the last step.
        contactEvents.removeAll(keepingCapacity: true)
        swap(&contactEvents, &pendingEvents)
        let b = bodies.ptr
        for i in 0..<awakeBodies.count {
            let body = b + Int(awakeBodies[i])
            body.pointee.center0 = body.pointee.center
            body.pointee.q0 = body.pointee.q
            body.pointee.deltaPosition = .zero
            body.pointee.deltaRotation = .identity
        }
    }

    private func record(_ phase: StepTrace.Phase, _ trace: StepTrace?) {
        guard let trace else { return }
        solver.storeImpulses(contacts)
        trace.record(phase, self)
    }

    private func integrateVelocities(_ ctx: StepContext) {
        let b = bodies.ptr, awake = awakeBodies.ptr, h = ctx.h
        let maxSpin = K.maxRotationPerSubstep * ctx.invH
        // Thrust, lift and drag depend on the velocities as they are now, so they go first and
        // once per substep. A world that does not fly skips both of these.
        if flight.hasParts { flight.applyParts(self, h) }
        let hasPlanets = !flight.planets.isEmpty
        for i in 0..<awakeBodies.count {
            let body = b + Int(awake[i])
            if body.pointee.type != .dynamic { continue }
            var v = body.pointee.linearVelocity, w = body.pointee.angularVelocity
            var gravity = ctx.gravity
            if hasPlanets { gravity += flight.planetGravity(at: body.pointee.center) }
            v += h * (body.pointee.gravityScale * gravity + body.pointee.invMass * body.pointee.force)
            w += h * body.pointee.invInertia * body.pointee.torque
            // Damping solved implicitly, dv/dt = -c·v: stable for any c.
            v *= 1 / (1 + h * body.pointee.linearDamping)
            w *= 1 / (1 + h * body.pointee.angularDamping)
            let speed2 = v.lengthSquared
            if speed2 > K.maxSpeed * K.maxSpeed { v *= K.maxSpeed / speed2.squareRoot() }
            body.pointee.linearVelocity = v
            body.pointee.angularVelocity = max(-maxSpin, min(maxSpin, w))
        }
    }

    private func integratePositions(_ ctx: StepContext) {
        let b = bodies.ptr, awake = awakeBodies.ptr, h = ctx.h
        let maxTurn = K.maxRotationPerSubstep
        for i in 0..<awakeBodies.count {
            let body = b + Int(awake[i])
            let move = h * body.pointee.linearVelocity, turn = max(-maxTurn, min(maxTurn, h * body.pointee.angularVelocity))
            body.pointee.center += move
            body.pointee.deltaPosition += move
            body.pointee.q = body.pointee.q.integrated(turn)
            body.pointee.deltaRotation = body.pointee.deltaRotation.integrated(turn)
        }
    }

    /// Clears forces and updates boxes. Fast bodies are set aside for `solveContinuous`.
    private func finalizeBodies() {
        let b = bodies.ptr, awake = awakeBodies.ptr, s = shapes.ptr
        parallelFor(awakeBodies.count, grain: 128, enabled: multithreaded) { range in
            for i in range {
                let body = b + Int(awake[i])
                body.pointee.force = .zero
                body.pointee.torque = 0
                let xf = body.pointee.transform
                var shape = body.pointee.shapeHead
                while shape != K.nullIndex {
                    s[Int(shape)].aabb = s[Int(shape)].geometry.aabb(xf)
                    shape = s[Int(shape)].next
                }
            }
        }
        // The tree is shared, so this part is serial. Few boxes leave their padding in one step.
        for i in 0..<awakeBodies.count {
            let index = awake[i]
            if continuousCollision && World.isFast(b[Int(index)]) { fastBodies.append(index); continue }
            var shape = b[Int(index)].shapeHead
            while shape != K.nullIndex {
                if !s[Int(shape)].paddedBox.contains(s[Int(shape)].aabb) { moveProxy(shape) }
                shape = s[Int(shape)].next
            }
        }
    }

    private func countObjects() {
        stats.bodies = bodies.count - freeBodies.count
        stats.shapes = shapes.count - freeShapes.count
        stats.awakeBodies = awakeBodies.count
        stats.contacts = contacts.count
        stats.touchingContacts = solver.constraints.count
        stats.particles = fluid.count
        stats.joints = jointCount
    }
}
