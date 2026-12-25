//! The driver: the wheel turned after the line of the test, and the pedals.

use kn_math::DVec3;
use kn_physics::Pose;
use kn_suspension::hands::{Ask, Foot};
use kn_units::{MetersPerSecond, NewtonMeters, Seconds};

use super::super::course::{RADIUS, line};
use super::super::driver::turned;
use super::super::ferry::Ferry;
use super::super::lines::Hoses;
use super::super::semi;
use super::super::towed::{Aid, Asks};
use super::{
    ABOARD, Axle, BEND, Cars, EASED, G, HOLD, NARROW, PAD, REACTS, SETTLE, STOPS, STRONG, SWINGS, TOWN, Test, WALK,
};

impl Cars {
    /// Turns the wheel: a driver's towards the line of the test, or the hands' that hold it, a key's or none.
    pub(super) fn steer(&mut self, pose: &Pose, speed: f64, dt: f64) {
        let asked = match self.test {
            Test::Free => {
                let key = self.hands.wheel;
                self.car.steered.ask =
                    if key == 0.0 { Ask::Loose } else { Ask::Hold(self.car.steered.lock() * key.clamp(-1.0, 1.0)) };
                self.car.steered.calm = None;
                return;
            }
            // It is held straight: what the trailer does is its own.
            Test::Park | Test::Tow { .. } | Test::Launch { .. } => 0.0,
            Test::Fold(_) => self.car.design.wheelbase / BEND,
            Test::Turn => self.round(pose),
            Test::LaneChange(_)
            | Test::Skidpad
            | Test::Brake { .. }
            | Test::Stop(_)
            | Test::Lines(_)
            | Test::Frost(_)
            | Test::Ferry
            | Test::Loose
            | Test::Rusty
            | Test::Flat { .. }
            | Test::Kerb { .. } => self.preview(pose, speed),
        };
        self.steer = turned(self.steer, asked, dt);
        // A driver who knows the course is as quick at speed as parked.
        self.car.steered.calm = Some(MetersPerSecond::new(0.0));
        self.car.steered.ask = Ask::Hold(self.car.steered.wheel(self.steer));
    }

    /// The steer that keeps it on its narrow circle at a walk: what the circle asks of its wheelbase, more where it is outside it or its nose
    /// points out of it.
    fn round(&self, pose: &Pose) -> f64 {
        let [_, front] = self.car.design.loaded();
        let long = self.car.design.wheelbase;
        // Its centre goes round outside its rear axle, whose own circle is smaller.
        let behind = front * long;
        let rear = libm::sqrt(NARROW * NARROW - behind * behind);
        let out = pose.position + DVec3::new(0.0, 0.0, NARROW);
        let far = libm::hypot(out.x, out.z);
        let nose = (pose.rotation * DVec3::X).dot(DVec3::new(out.x, 0.0, out.z)) / far - behind / far;
        libm::atan(long / rear) + 0.3 * (far - NARROW) + nose
    }

    /// The steer that follows the test's line.
    fn preview(&self, pose: &Pose, speed: f64) -> f64 {
        let (ahead, left) = (pose.rotation * DVec3::X, pose.rotation * -DVec3::Z);
        let [v, w] = self.car.motion();
        let at = pose.position;
        let width = (self.car.design.size[2], self.kind.truck());
        // The line's point about `d` on, seen from the vehicle: how far to its left.
        let line = |d: f64| {
            let to = match self.test {
                Test::Skidpad => {
                    // The circle's centre is a radius to the start's left.
                    let centre = DVec3::new(0.0, 0.0, -RADIUS);
                    let out = at - centre;
                    let round = libm::atan2(-out.z, out.x) + d / RADIUS;
                    centre + DVec3::new(libm::cos(round), 0.0, -libm::sin(round)) * RADIUS
                }
                Test::LaneChange(_) => {
                    let x = at.x + d * ahead.x;
                    DVec3::new(x, 0.0, line(&self.lanes, width, x - self.run_up()))
                }
                _ => DVec3::new(at.x + d * ahead.x, 0.0, 0.0),
            };
            (to - at).dot(left)
        };
        self.learnt.preview(speed, [v.dot(left), w.dot(DVec3::Y)], line)
    }

    /// Works the pedals.
    pub(super) fn pedals(&mut self, speed: f64, begun: bool, dt: f64) {
        let mass = self.car.design.mass + if self.car.semi.is_some() { semi::MASS } else { 0.0 };
        let [made_for, _] = self.car.design.loaded();
        let hold = |asked: f64| HOLD * mass * (asked - speed);
        let (push, brake) = match self.test {
            Test::LaneChange(v) => (if begun { 0.0 } else { hold(v) }, 0.0),
            Test::Skidpad if self.ended.is_some() => (0.0, 0.0),
            Test::Skidpad => (hold(PAD.0 + PAD.1 * (self.clock - SETTLE).max(0.0)), 0.0),
            Test::Turn => (hold(WALK), 0.0),
            Test::Brake { .. } | Test::Stop(_) | Test::Frost(_) | Test::Fold(_) | Test::Lines(_) if !begun => {
                (hold(self.test.stop().map_or(0.0, |s| s.from.value())), 0.0)
            }
            // The driver sees that it is gone, and stops.
            Test::Tow { .. } if self.adrift > REACTS => (0.0, STOPS / (STRONG * G)),
            Test::Tow { speed, .. } if self.clock - SETTLE < SWINGS && self.ended.is_none() => {
                // Once the car has had to brake against its trailer, its driver goes on slower.
                (hold(if self.watch.warned { EASED * speed } else { speed }), 0.0)
            }
            // Then the driver stops, unless it has folded up.
            Test::Tow { .. } => (0.0, if self.ended.is_some() { 0.0 } else { STOPS / (STRONG * G) }),
            // The driver lifts off once the wheel has gone.
            Test::Loose => (if self.reading.nuts.is_some_and(|n| n.off) { 0.0 } else { hold(TOWN) }, 0.0),
            // And brakes gently once the spring has.
            Test::Rusty if self.reading.springs.is_some_and(|s| s.broken > 0) => (0.0, 0.2),
            Test::Rusty => (hold(TOWN), 0.0),
            Test::Kerb { speed: v, .. } => {
                let x = self.car.pose().position.x;
                match self.kerb.as_ref().and_then(|k| k.holds(x, v)) {
                    Some(v) => (hold(v), if speed > v + 1.0 { 0.4 } else { 0.0 }),
                    None => (0.0, 0.3),
                }
            }
            // The driver goes on until it comes apart, and then stops.
            Test::Flat { speed: v, .. } if self.holed.is_none_or(|h| h.goes(self.clock - SETTLE)) => (hold(v), 0.0),
            Test::Flat { .. } => (0.0, 0.3),
            Test::Ferry => {
                let left = self.ferry.as_ref().map_or(0.0, Ferry::stop) - self.car.pose().position.x;
                let (cruise, slowing) = ABOARD;
                if left > 0.5 * cruise * cruise / slowing {
                    (hold(cruise), 0.0)
                } else {
                    (0.0, slowing * mass / (STRONG * G * made_for))
                }
            }
            // The engine turns the wheels by its own shafts once the clutch is in; before that and at the end its brakes are on.
            Test::Launch { .. } => (0.0, if begun && self.ended.is_none() { 0.0 } else { 1.0 }),
            Test::Lines(Hoses::Supply) => (0.0, 0.0),
            Test::Brake { .. } | Test::Stop(_) | Test::Frost(_) | Test::Fold(_) | Test::Lines(_) | Test::Park => {
                (0.0, 1.0)
            }
            Test::Free => {
                let way = if self.hands.back { -0.3 } else { 1.0 };
                for (foot, asked) in self.feet.iter_mut().zip([self.hands.throttle, self.hands.brake]) {
                    foot.press(asked, Seconds::new(dt));
                }
                let [Foot(throttle), Foot(brake)] = self.feet;
                (throttle * way * mass * G, brake)
            }
        };
        let asks = self.calms(speed, dt);
        let (push, brake) = if asks.cut { (0.0, brake.max(asks.all)) } else { (push, brake) };
        let filling = self.car.design.filling;
        let pedal = brake;
        self.filled += (brake - self.filled) * if filling > 0.0 { -libm::expm1(-dt / filling) } else { 1.0 };
        let brake = self.filled;
        if let Some(towed) = &mut self.car.towed {
            towed.lit = brake > 0.01;
        }
        let power = self.car.design.power / speed.abs().max(1.0);
        // No more than its engine gives, and no more than half its weight.
        let push = push.clamp(-power, power).clamp(-0.5 * mass * G, 0.5 * mass * G);
        let radius = self.car.corners.get(2).map_or(0.3, |c| c.tyre.size().free.value());
        match &self.engine {
            Some(engine) if begun && self.ended.is_none() => engine.prepare(&mut self.car, dt),
            _ => self.car.drive(push * radius),
        }
        let abs = !matches!(self.test, Test::Brake { abs: false, .. } | Test::Park);
        let works = |axle: Axle| abs && self.test != Test::Fold(Some(axle));
        let dead = [Axle::Steer, Axle::Drive].map(|axle| !works(axle));
        if let Some(semi) = &mut self.car.semi {
            if let (Test::Lines(hoses), true) = (self.test, begun) {
                semi.lines.tear(hoses);
            }
            semi.brake(&self.car.world, (pedal, filling), (works(Axle::Trailer), speed), dt);
        }
        let track = self.car.design.track;
        for n in 0..self.car.corners.len() {
            let rim = self.car.rim(n);
            let front = self.car.design.brakes;
            let share = if n < 2 { front } else { 1.0 - front };
            let share = share * self.car.eased(n);
            let (Some(c), Some(channel)) = (self.car.corners.get_mut(n), self.channels.get_mut(n)) else { continue };
            let full = STRONG * 0.5 * share * made_for * G * c.tyre.size().free.value();
            let abs = !dead.get(n / 2).copied().unwrap_or(false);
            // Its controller brakes the left wheels to turn it left, by the arm of half its track.
            let side = asks.yaw * if n % 2 == 0 { 1.0 } else { -1.0 };
            let against = side.max(0.0) * share * 2.0 / track * c.tyre.size().free.value();
            let pass =
                if abs && brake + against > 0.0 { channel.pass((n < 2, filling), [rim, speed], dt) } else { 1.0 };
            c.tyre.set_brake(NewtonMeters::new((full * brake + against) * pass));
        }
    }

    /// What its controller asks against a swinging trailer, where it has one.
    fn calms(&mut self, speed: f64, dt: f64) -> Asks {
        if !matches!(self.test, Test::Tow { aid: Aid::Car, .. }) || self.ended.is_some() {
            return Asks::default();
        }
        let [_, turns] = self.car.motion();
        self.watch.car(turns.y, speed, dt)
    }
}
