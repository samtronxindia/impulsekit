extension World {
    /// Nearest hit, or nil. Sensors are skipped.
    public func rayCast(from a: Vec2, to b: Vec2, mask: UInt32 = .max) -> RayHit? {
        var best: RayHit?
        broadPhase.rayCast(from: a, to: b) { index, maxFraction in
            let s = self.shapes.ptr + Int(index)
            if s.pointee.isSensor || s.pointee.filter.category & mask == 0 { return maxFraction }
            let xf = self.bodies[s.pointee.body].transform
            guard let hit = s.pointee.geometry.rayCast(from: xf.unapply(a), to: xf.unapply(b)),
                  hit.fraction < best?.fraction ?? .infinity else { return maxFraction }
            best = RayHit(shape: self.shapeID(index), point: a + hit.fraction * (b - a), normal: xf.q.rotate(hit.normal), fraction: hit.fraction)
            return min(maxFraction, hit.fraction)
        }
        return best
    }

    /// Shapes whose boxes overlap `box`. Return false to stop.
    public func query(_ box: AABB, _ body: (ShapeID) -> Bool) {
        broadPhase.query(box) { index in
            // The tree's boxes are padded; compare with the tight one.
            self.shapes[index].aabb.overlaps(box) ? body(self.shapeID(index)) : true
        }
    }

    /// Topmost dynamic body at a point; `radius` forgives a finger's inaccuracy.
    ///
    /// Topmost is the shape added last, which is also drawn last. A body under the point beats one
    /// that is only near.
    public func body(at point: Vec2, radius: Float = 0) -> BodyID? {
        var best = K.nullIndex, bestDistance = max(radius, 0)
        broadPhase.query(AABB(lower: point - bestDistance, upper: point + bestDistance)) { index in
            let s = self.shapes[index], b = self.bodies[s.body]
            if b.type != .dynamic || s.isSensor { return true }
            let d = max(0, s.geometry.signedDistance(b.transform.unapply(point)).distance)
            if d < bestDistance || (d == bestDistance && index > best) { best = index; bestDistance = d }
            return true
        }
        return best == K.nullIndex ? nil : bodyID(shapes[best].body)
    }

    /// Pushes bodies (and fluid) away from a point.
    ///
    /// Each shape gets `impulsePerMeter` (N·s/m) times its width as seen from the center, fading
    /// linearly to nothing at `radius`. So big objects catch more of the blast, as they should.
    public func explode(at center: Vec2, radius: Float, impulsePerMeter: Float) {
        guard radius > 0, impulsePerMeter.isFinite else { return }
        broadPhase.query(AABB(lower: center - radius, upper: center + radius)) { index in
            let s = self.shapes[index], b = self.bodies[s.body]
            if b.type != .dynamic || s.isSensor { return true }
            let xf = b.transform
            let (distance, normal) = s.geometry.signedDistance(xf.unapply(center))
            if distance >= radius { return true }
            let nearest = center - max(distance, 0) * xf.q.rotate(normal)
            var direction = (xf.apply(s.geometry.centroid) - center).normalized
            if direction == .zero { direction = Vec2(0, 1) }
            let side = xf.q.unrotate(direction.leftPerp)
            var low = Float.infinity, high = -Float.infinity
            for i in 0..<Int(s.geometry.count) {
                let x = s.geometry.point(i).dot(side)
                low = min(low, x); high = max(high, x)
            }
            let width = high - low + 2 * s.geometry.radius
            let impulse = impulsePerMeter * width * (1 - max(distance, 0) / radius)
            self.wakeBody(s.body)
            self.bodies[s.body].applyImpulse(impulse * direction, atOffset: nearest - b.center)
            return true
        }
        // A particle of the liquid is as wide as its spacing and weighs density · spacing².
        fluid.applyRadialImpulse(at: center, radius: radius, strength: impulsePerMeter / max(fluid.config.density * fluid.config.spacing, 1e-6))
    }
}

extension ConvexShape {
    /// Distance from the centroid to the nearest surface.
    var innerRadius: Float { count == 1 ? radius : max(0, -signedDistance(centroid).distance) }
}
