// Every stored property of every saved struct, once. `SaveCoder` says how one list does for both
// writing and reading. The tests fail when a struct has a property that is not listed here.
//
// Classes, and structs with private state, save themselves at the end of their own files.

// Ids can only be made here, because their parts are constants.
extension BodyID: Saved {
    static let none = BodyID(index: K.nullIndex, generation: 0)
    mutating func save(_ c: SaveCoder) {
        var i = index, g = generation
        c.value(&i); c.value(&g)
        self = BodyID(index: i, generation: g)
    }
}
extension ShapeID: Saved {
    static let none = ShapeID(index: K.nullIndex, generation: 0)
    mutating func save(_ c: SaveCoder) {
        var i = index, g = generation
        c.value(&i); c.value(&g)
        self = ShapeID(index: i, generation: g)
    }
}
extension JointID: Saved {
    static let none = JointID(index: K.nullIndex, generation: 0)
    mutating func save(_ c: SaveCoder) {
        var i = index, g = generation
        c.value(&i); c.value(&g)
        self = JointID(index: i, generation: g)
    }
}
extension Flight.WingID: Saved {
    mutating func save(_ c: SaveCoder) { var s = serial; c.value(&s); self = Flight.WingID(serial: s) }
}
extension Flight.PropellerID: Saved {
    mutating func save(_ c: SaveCoder) { var s = serial; c.value(&s); self = Flight.PropellerID(serial: s) }
}
extension Flight.ThrusterID: Saved {
    mutating func save(_ c: SaveCoder) { var s = serial; c.value(&s); self = Flight.ThrusterID(serial: s) }
}

// MARK: Bodies and shapes

extension Body: Saved {
    mutating func save(_ c: SaveCoder) {
        c.value(&linearVelocity); c.value(&angularVelocity); c.value(&invMass); c.value(&invInertia)
        c.value(&deltaRotation); c.value(&deltaPosition)
        c.value(&q); c.value(&center); c.value(&q0); c.value(&center0)
        c.value(&force); c.value(&torque); c.value(&mass); c.value(&inertia); c.value(&localCenter)
        c.value(&linearDamping); c.value(&angularDamping); c.value(&gravityScale); c.value(&sleepTime)
        c.value(&shapeHead); c.value(&jointHead); c.value(&contactHead); c.value(&island); c.value(&awakeSlot)
        c.value(&minExtent); c.value(&maxExtent); c.value(&type)
        c.value(&isAlive); c.value(&isAwake); c.value(&allowSleep); c.value(&fixedRotation); c.value(&isBullet)
        c.value(&generation); c.value(&userData); c.value(&fuel); c.value(&fuelPoint)
    }
}
extension Shape: Saved {
    mutating func save(_ c: SaveCoder) {
        c.value(&geometry); c.value(&body); c.value(&next); c.value(&proxy); c.value(&aabb); c.value(&paddedBox)
        c.value(&filter); c.value(&density); c.value(&friction); c.value(&restitution)
        c.value(&isSensor); c.value(&isAlive); c.value(&generation); c.value(&userData)
    }
}
extension ConvexShape: Saved {
    mutating func save(_ c: SaveCoder) {
        c.value(&xs); c.value(&ys); c.value(&nxs); c.value(&nys)
        c.value(&centroid); c.value(&radius); c.value(&count)
    }
}
extension Filter: Saved {
    mutating func save(_ c: SaveCoder) { c.value(&category); c.value(&mask); c.value(&group) }
}

// MARK: Contacts

extension Contact: Saved {
    mutating func save(_ c: SaveCoder) {
        c.value(&shapeA); c.value(&shapeB); c.value(&bodyA); c.value(&bodyB)
        c.value(&nextA); c.value(&prevA); c.value(&nextB); c.value(&prevB); c.value(&awakeSlot)
        c.value(&friction); c.value(&restitution); c.value(&isSensor); c.value(&isTouching); c.value(&manifold)
    }
}
extension Manifold: Saved {
    mutating func save(_ c: SaveCoder) { c.value(&normal); c.value(&count); c.value(&p0); c.value(&p1) }
}
extension ManifoldPoint: Saved {
    mutating func save(_ c: SaveCoder) {
        c.value(&point); c.value(&separation); c.value(&anchorA); c.value(&anchorB)
        c.value(&normalImpulse); c.value(&tangentImpulse); c.value(&maxNormalImpulse); c.value(&normalVelocity)
        c.value(&id); c.value(&persisted)
    }
}
extension ContactEvent: Saved {
    static let blank = ContactEvent(kind: .begin, shapeA: .none, shapeB: .none)
    mutating func save(_ c: SaveCoder) {
        c.value(&kind); c.value(&shapeA); c.value(&shapeB); c.value(&point); c.value(&normal); c.value(&speed)
    }
}

// MARK: Joints

extension Joint: Saved {
    mutating func save(_ c: SaveCoder) {
        c.value(&kind); c.value(&isAlive); c.value(&collideConnected); c.value(&enableLimit); c.value(&enableMotor); c.value(&isActive)
        c.value(&bodyA); c.value(&bodyB); c.value(&nextA); c.value(&nextB)
        c.value(&localAnchorA); c.value(&localAnchorB); c.value(&localAxisA); c.value(&target)
        c.value(&referenceAngle); c.value(&length); c.value(&springHertz); c.value(&dampingRatio)
        c.value(&lowerLimit); c.value(&upperLimit); c.value(&motorSpeed); c.value(&maxMotorForce)
        c.value(&maxForce); c.value(&breakForce)
        c.value(&invMassA); c.value(&invInertiaA); c.value(&invMassB); c.value(&invInertiaB)
        c.value(&offsetA); c.value(&offsetB); c.value(&centerDelta); c.value(&spring); c.value(&h)
        c.value(&linearImpulse); c.value(&angularImpulse); c.value(&springImpulse); c.value(&motorImpulse)
        c.value(&lowerImpulse); c.value(&upperImpulse); c.value(&peakImpulse)
        c.value(&linearError); c.value(&angularError); c.value(&springError); c.value(&angle); c.value(&axis)
        c.value(&generation); c.value(&userData)
    }
}
extension Gains: Saved {
    mutating func save(_ c: SaveCoder) { c.value(&velocity); c.value(&position); c.value(&decay) }
}

// MARK: Liquid

extension ParticleFluid.Config: Saved {
    mutating func save(_ c: SaveCoder) {
        c.value(&spacing); c.value(&density); c.value(&viscosity); c.value(&surfaceTension); c.value(&maxParticles)
    }
}

// MARK: Flight

extension Air: Saved {
    mutating func save(_ c: SaveCoder) { c.value(&density); c.value(&scaleHeight); c.value(&wind) }
}
extension Flight.Planet: Saved {
    mutating func save(_ c: SaveCoder) { c.value(&center); c.value(&radius); c.value(&surfaceGravity) }
}
extension DragStore.Entry: Saved {
    static let blank = DragStore.Entry(body: .none)
    mutating func save(_ c: SaveCoder) {
        c.value(&body); c.value(&area); c.value(&center); c.value(&spinRadius); c.value(&force); c.value(&lift)
    }
}
extension WingStore.Entry: Saved {
    static let blank = WingStore.Entry(id: Flight.WingID(serial: 0), body: .none, wing: Flight.Wing(), chord: .identity)
    mutating func save(_ c: SaveCoder) {
        c.value(&id); c.value(&body); c.value(&wing); c.value(&chord); c.value(&deflection); c.value(&state)
    }
}
extension Flight.Wing: Saved {
    mutating func save(_ c: SaveCoder) {
        c.value(&position); c.value(&angle); c.value(&area); c.value(&airfoil); c.value(&controlEffect)
    }
}
extension Flight.Airfoil: Saved {
    mutating func save(_ c: SaveCoder) {
        c.value(&aspectRatio); c.value(&stallAngle); c.value(&zeroLiftAngle); c.value(&profileDrag); c.value(&efficiency)
    }
}
extension Flight.WingState: Saved {
    mutating func save(_ c: SaveCoder) {
        c.value(&angleOfAttack); c.value(&liftCoefficient); c.value(&dragCoefficient); c.value(&isStalled)
        c.value(&airspeed); c.value(&lift); c.value(&drag)
    }
}
extension PropellerEntry: Saved {
    static let blank = PropellerEntry(id: Flight.PropellerID(serial: 0), body: .none, propeller: Flight.Propeller(staticThrust: 0, topSpeed: 1), axis: .zero)
    mutating func save(_ c: SaveCoder) {
        c.value(&id); c.value(&body); c.value(&propeller); c.value(&axis); c.value(&throttle); c.value(&force)
    }
}
extension Flight.Propeller: Saved {
    mutating func save(_ c: SaveCoder) { c.value(&position); c.value(&angle); c.value(&staticThrust); c.value(&topSpeed) }
}
extension ThrusterStore.Entry: Saved {
    static let blank = ThrusterStore.Entry(id: Flight.ThrusterID(serial: 0), body: .none, thruster: Flight.Thruster(maxThrust: 0))
    mutating func save(_ c: SaveCoder) {
        c.value(&id); c.value(&body); c.value(&thruster); c.value(&throttle); c.value(&gimbal); c.value(&force)
    }
}
extension Flight.Thruster: Saved {
    mutating func save(_ c: SaveCoder) {
        c.value(&position); c.value(&direction); c.value(&maxThrust); c.value(&exhaustSpeed); c.value(&maxGimbal)
    }
}
