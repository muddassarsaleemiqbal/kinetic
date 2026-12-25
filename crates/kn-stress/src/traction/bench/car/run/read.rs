//! What is read of a vehicle after each step, and whether its test is over.

use kn_math::DVec3;
use kn_physics::Pose;

use super::super::course::{RADIUS, line};
use super::super::nuts::Loose;
use super::super::rusty;
use super::{BEAT, Cars, FOLDED, G, GUST, JACKED, LINEAR, NARROW, OVER, PAD, QUICK, SETTLE, SWINGS, Test, across};

impl Cars {
    /// Reads the vehicle after its step.
    pub(super) fn read(&mut self, begun: bool, dt: f64) {
        let (pose, [v, w]) = (self.car.pose(), self.car.motion());
        let ahead = pose.rotation * DVec3::X;
        let left = pose.rotation * -DVec3::Z;
        let speed = v.length();
        let yaw = w.dot(DVec3::Y);
        let mut sides = [0.0; 4];
        for (side, c) in sides.iter_mut().zip(&self.car.corners) {
            *side = across(&c.tyre, &self.car.world, left);
        }
        let force: f64 = sides.iter().sum();
        // An articulated truck's tractor carries the kingpin's load round too.
        let carries = if self.car.semi.is_some() { self.car.design.loaded()[0] } else { self.car.design.mass };
        let lateral = force / (carries * G);
        let r = &mut self.reading;
        r.time = (self.clock - SETTLE).max(0.0);
        r.speed = speed;
        let felt = self.car.steered.steering.felt;
        r.steer = self.car.steered.steers(felt.angle);
        r.torque = felt.torque;
        r.lateral += (lateral - r.lateral) * (dt / 0.1);
        if begun {
            r.most = r.most.max(r.lateral.abs());
        }
        r.yaw = yaw;
        r.slide = if speed > 1.0 { libm::atan2(v.dot(left), v.dot(ahead)) } else { 0.0 };
        r.roll = -libm::asin((pose.rotation * DVec3::Z).y.clamp(-1.0, 1.0));
        for (n, c) in self.car.corners.iter().enumerate() {
            if let (Some(load), Some(slip)) = (r.loads.get_mut(n), r.slips.get_mut(n)) {
                *load = c.tyre.load().value();
                let goes = self.car.along(n);
                *slip = if goes > 1.0 { 1.0 - self.car.rim(n) / goes } else { 0.0 };
            }
        }
        r.pulled = self.car.towed.as_ref().map(|t| t.reading(&self.car.world));
        if let Some(semi) = &self.car.semi {
            r.pulled = Some(semi.reading(&self.car.world));
        }
        if let Some(p) = r.pulled.as_mut() {
            self.adrift += if p.adrift.is_some() { dt } else { 0.0 };
            if r.time > GUST.1 && r.time < SWINGS && self.ended.is_none() {
                self.swings.add(p.angle, p.rate);
            }
            p.damping = self.swings.damping();
            p.wide = self.swings.wide();
            p.calmed |= self.watch.on.is_some();
        }
        if self.engine.is_some() && begun && self.ended.is_none() {
            self.start_reads(speed, dt);
        }
        let r = &mut self.reading;
        if let Some(kerb) = self.kerb.as_mut() {
            // Once it is slowing, what it reads is its stop's.
            if speed > 1.0 {
                kerb.read(&self.car, [sides[0], sides[1]], dt);
            }
            r.bent = Some(kerb.done);
        }
        r.flat = self.holed.map(|h| h.done);
        r.nuts = self.nuts.as_ref().map(Loose::reading);
        r.springs = if self.test == Test::Rusty { rusty::reading(&self.car) } else { None };
        r.air = self.car.air.as_ref().map(|air| {
            let mut bags = air.bags(&self.car.world).map(|(bar, height)| [bar.value(), height.value()]);
            ([(); 2].map(|()| bags.next().unwrap_or_default()), air.main().value())
        });
        r.afloat = self.ferry.as_ref().map(|f| f.sits(&self.car.world));
        if begun && self.ended.is_none() {
            self.follow(&pose, speed);
        }
    }

    /// Reads a hard start: the axle's nose, the beat of the rear tyres' load, and the time it takes.
    fn start_reads(&mut self, speed: f64, dt: f64) {
        let mut s = self.reading.start.unwrap_or_default();
        let wound = self.car.live.map_or(0.0, |l| l.wound(&self.car.world, self.car.body));
        s.wound = [wound, s.wound[1].max(wound.abs())];
        let [_, _, left, right] = self.reading.loads;
        let [least, most, lasted] = &mut self.swing;
        (*least, *most, *lasted) = (least.min(left.min(right)), most.max(left.max(right)), *lasted + dt);
        if *lasted >= BEAT {
            let half = 0.5 * (*most - *least);
            s.beats = [half, s.beats[1].max(half)];
            self.swing = [f64::INFINITY, 0.0, 0.0];
        }
        if left.min(right) <= 0.0 {
            s.light += dt;
        }
        if s.took.is_none() && speed > QUICK {
            s.took = Some(self.reading.time);
        }
        self.reading.start = Some(s);
    }

    /// Follows the test: how far, how near its line, and whether it is over.
    fn follow(&mut self, pose: &Pose, speed: f64) {
        let gone = pose.position - self.start;
        let over = match self.test {
            Test::LaneChange(_) => {
                self.cones(pose);
                let x = pose.position.x - self.run_up();
                self.reading.off = pose.position.z - line(&self.lanes, (self.car.design.size[2], self.kind.truck()), x);
                self.reading.distance = x;
                self.lanes.last().is_some_and(|l| x > l.along[1] + self.car.design.size[0])
            }
            Test::Skidpad => {
                let out = pose.position - DVec3::new(0.0, 0.0, -RADIUS);
                self.reading.off = libm::hypot(out.x, out.z) - RADIUS;
                self.reading.distance += speed * self.car.world.settings().step.value();
                self.gradient(speed);
                // One whose inner wheel lifts first drives no faster.
                // An articulated truck stops gaining long before: it lifts the wheel that drives it.
                let long = if self.kind.folds() { 50.0 } else { 85.0 };
                (self.reading.off.abs() > PAD.2 && self.reading.time > 2.0) || self.reading.time > long
            }
            Test::Brake { .. } | Test::Stop(_) | Test::Lines(_) | Test::Frost(_) => {
                self.reading.distance = gone.length();
                self.reading.off = pose.position.z;
                speed < 0.05
            }
            Test::Ferry => {
                self.reading.distance = gone.x;
                self.reading.off = pose.position.z;
                speed < 0.05 && self.ferry.as_ref().is_some_and(|f| pose.position.x > f.stop() - 2.0)
            }
            Test::Loose => {
                self.reading.distance = gone.length();
                self.reading.off = pose.position.z;
                speed < 0.2 && self.reading.nuts.is_some_and(|n| n.off)
            }
            Test::Rusty => {
                self.reading.distance = gone.length();
                self.reading.off = pose.position.z;
                speed < 0.05 && self.reading.springs.is_some_and(|s| s.broken > 0)
            }
            Test::Launch { .. } => {
                self.reading.distance = gone.length();
                self.reading.off = pose.position.z;
                self.reading.start.is_some_and(|s| s.took.is_some())
            }
            Test::Kerb { .. } | Test::Flat { .. } => {
                self.reading.distance = gone.length();
                self.reading.off = pose.position.z;
                speed < 0.05
            }
            Test::Park => {
                self.reading.distance = gone.length();
                false
            }
            Test::Fold(_) => {
                self.reading.distance = gone.length();
                self.reading.off = pose.position.z;
                speed.abs() < 0.05 || self.reading.pulled.is_some_and(|p| p.angle.abs() > JACKED)
            }
            Test::Turn => self.sweep(speed),
            Test::Tow { .. } => {
                self.reading.distance = gone.length();
                self.reading.off = pose.position.z;
                match self.reading.pulled.and_then(|p| p.adrift) {
                    Some(a) => speed < 0.05 && a.speed < 0.05,
                    None => speed < 0.05 || self.reading.pulled.is_some_and(|p| p.angle.abs() > FOLDED),
                }
            }
            Test::Free => {
                self.reading.distance = gone.length();
                false
            }
        };
        let over = over || self.reading.roll.abs() > OVER;
        if over {
            self.ended = Some(self.clock);
        }
        self.reading.over = over;
    }

    /// Takes how far out and in its sides are on its circle, over a quarter of a round after its first. True once that is done.
    fn sweep(&mut self, speed: f64) -> bool {
        self.reading.distance += speed * self.car.world.settings().step.value();
        let rounds = self.reading.distance / (2.0 * core::f64::consts::PI * NARROW);
        let middle = DVec3::new(0.0, 0.0, -NARROW);
        if rounds > 1.0
            && let Some(semi) = &self.car.semi
        {
            let inner = semi.clears(&self.car.world, middle);
            let outer = self.car.reaches(middle);
            let [out, inside] = self.reading.swept.unwrap_or([outer, inner]);
            self.reading.swept = Some([out.max(outer), inside.min(inner)]);
        }
        rounds > 1.25
    }

    /// Adds this step to the circle's line of steer beyond Ackermann against side acceleration, and reads its slope.
    fn gradient(&mut self, speed: f64) {
        let d = self.car.design;
        let r = &mut self.reading;
        let a = r.yaw * speed / G;
        let extra = r.steer - if speed > 0.1 { d.wheelbase * r.yaw / speed } else { 0.0 };
        if (LINEAR[0]..LINEAR[1]).contains(&a) {
            for (sum, add) in self.sums.iter_mut().zip([1.0, a, extra, a * a, a * extra]) {
                *sum += add;
            }
        } else if a >= LINEAR[1] && r.gradient.is_none() {
            let [n, x, y, xx, xy] = self.sums;
            let spread = n * xx - x * x;
            if spread > 0.0 {
                r.gradient = Some(((n * xy - x * y) / spread).to_degrees());
            }
        }
    }

    /// Counts the cones the body's sides have crossed.
    fn cones(&mut self, pose: &Pose) {
        let [l, _, w] = self.car.design.size;
        let up = self.run_up();
        let middle = DVec3::new(-(self.car.design.front - 0.5) * self.car.design.wheelbase, 0.0, 0.0);
        let mut n = 0;
        for lane in &self.lanes {
            for [x, z] in lane.cones() {
                // The cone in the body's own frame.
                let at = pose.rotation.inverse() * (DVec3::new(x + up, pose.position.y, z) - pose.position) - middle;
                if at.x.abs() < 0.5 * l && at.z.abs() < 0.5 * w && !self.struck.contains(&n) {
                    self.struck.push(n);
                }
                n += 1;
            }
        }
        // A corner that has gone round the end of a row and is outside its lane has taken it too.
        for x in [-0.5, 0.5] {
            for z in [-0.5, 0.5] {
                let corner = pose.position + pose.rotation * (middle + DVec3::new(x * l, 0.0, z * w));
                let at = [corner.x - up, corner.z];
                if self.lanes.iter().any(|lane| lane.outside(at)) && self.struck.is_empty() {
                    self.struck.push(usize::MAX);
                }
            }
        }
        self.reading.cones = self.struck.len();
    }
}
