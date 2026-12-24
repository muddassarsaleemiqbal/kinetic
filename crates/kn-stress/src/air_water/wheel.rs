//! A wheel of AW4's trucks and AW5's aircraft: a spring and damper from its mount to the ground, and its tyre's brush across the
//! road (`kn_tyre::brush`, after Pacejka, *Tire and Vehicle Dynamics*, 3rd ed., 2012, §3.2) with the drive along it,
//! both inside the friction circle of its load. The wheel has no body of its own: it rolls at the road's speed, so the
//! drive is a force at the patch and the tyre's slip is its slip angle alone. One on a castor's leg ([`Wheel::castored`]) swings about it as its
//! tyre, its spring and its damper have it (`kn_tyre::castor`). It keeps how far it has rolled, for a drawing ([`Wheel::seen`]).

use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyId, Burden, Pose};
use kn_suspension::gas::Strut as Leg;
use kn_tyre::brush::{Brush, Slip};
use kn_tyre::castor::{Castor, Drawn, Swing};
use kn_units::{Meters, MetersPerSecond, Newtons, Radians, RadiansPerSecond, Seconds};

use crate::seen::Roll;

/// A wheel's spring and tyre.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Strut {
    /// The spring's rate, N/m, its damping, N·s/m, and its free length from the mount to the wheel's centre, m.
    pub spring: (f64, f64, f64),
    /// The tyre's rolling radius, m.
    pub radius: f64,
    /// The tyre's slip and cornering stiffnesses, N per unit slip, and its patch's half-length, m.
    pub tyre: (f64, f64, f64),
    /// The tyre's width, m.
    pub width: f64,
    /// The load its leg bends and stays bent past, N; none for a leg that carries whatever comes.
    pub bends: Option<f64>,
}

/// An oleo leg in a wheel's spring's place: its strut, and its tyre's stiffness, N/m.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Oleo {
    /// The strut.
    pub strut: Leg,
    /// Its tyre's stiffness, N/m.
    pub tyre: f64,
}

impl Strut {
    /// A light truck's: 265/70 R17 near its rated load.
    pub const TRUCK: Self = Self {
        spring: (64_000.0, 3_900.0, 0.4),
        radius: RADIUS,
        tyre: (80_000.0, 60_000.0, 0.1),
        width: 0.265,
        bends: None,
    };
    /// A light aircraft's leg: a 6.00-6 tyre on a spring steel leg that sits 8 cm down under a third of 1,175 kg, and bends past some three
    /// times its share of the weight, which the 3.05 m/s that CS 23.473 has it land at comes just short of (estimates).
    pub const AIRCRAFT: Self = Self {
        spring: (48_000.0, 4_500.0, 0.55),
        radius: 0.2,
        tyre: (40_000.0, 25_000.0, 0.06),
        width: 0.15,
        bends: Some(17_000.0),
    };
}

/// The trucks' tyres' rolling radius, m.
pub const RADIUS: f64 = 0.4;
/// Sliding friction as a share of the peak (Savkoor's ratio held fixed).
const SLIDING: f64 = 0.8;
/// The speed below which the slip is read against this speed, m/s.
const LOW: f64 = 2.0;

/// A wheel on its chassis.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wheel {
    /// Where its spring meets the chassis, in the chassis's axes.
    pub mount: DVec3,
    /// Whether it steers.
    pub steered: bool,
    /// Its spring and tyre.
    pub strut: Strut,
    /// How far its middle hangs under the mount, m, its steer, rad, its turn, rad, and how fast it turns, rad/s.
    stance: [f64; 4],
    /// The leg it swings on, if it is a castor, and where it stands.
    leg: Option<(Castor, Swing)>,
    /// The oleo it stands on, if it has one, and how far in that stands, m.
    oleo: Option<(Oleo, f64)>,
    /// How far its leg has been bent for good, m.
    bent: f64,
}

impl Wheel {
    /// A wheel on `strut` from `mount` in its chassis's axes, hanging clear of the ground; `steered` or not.
    #[must_use]
    pub const fn new(mount: DVec3, steered: bool, strut: Strut) -> Self {
        Self { mount, steered, strut, stance: [strut.spring.2, 0.0, 0.0, 0.0], leg: None, oleo: None, bent: 0.0 }
    }

    /// The same on a castor's `leg`, whose spring steers it.
    #[must_use]
    pub fn castored(self, leg: Castor) -> Self {
        Self { leg: Some((leg, Swing::default())), ..self }
    }

    /// The same on an oleo leg.
    #[must_use]
    pub const fn on_oleo(self, oleo: Oleo) -> Self {
        Self { oleo: Some((oleo, 0.0)), ..self }
    }

    /// Folds its leg away from under it, `left` m of it under its mount.
    pub const fn fold(&mut self, left: f64) {
        (self.oleo, self.strut.spring) = (None, (0.0, 0.0, left));
    }

    /// How far its leg is bent for good, m.
    #[must_use]
    pub const fn bent(&self) -> f64 {
        self.bent
    }

    /// What its leg carries squeezed by `squeeze` and closing at `closing`, N, bending for good what is more than its steel bears.
    fn bears(&mut self, squeeze: f64, closing: f64, step: Seconds) -> f64 {
        if let Some((oleo, inside)) = &mut self.oleo {
            let (now, force) = oleo.strut.settles(Meters::new(*inside), Meters::new(squeeze), oleo.tyre, step);
            *inside = now.value();
            return force.value();
        }
        let (rate, damping, long) = self.strut.spring;
        let sprung = squeeze - self.bent;
        let force = det::max(rate * sprung + damping * closing, 0.0);
        match self.strut.bends.filter(|most| force > *most) {
            // Its steel gives at what it bears, and takes up all of the closing that the leg's own spring and damping do not.
            Some(most) => {
                let springs = (most - rate * sprung) / damping;
                self.bent = det::clamp(self.bent + (closing - springs) * step.value(), self.bent, long);
                most
            }
            None => force,
        }
    }

    /// Its castor's leg, to wear or mend.
    pub fn leg(&mut self) -> Option<&mut Castor> {
        self.leg.as_mut().map(|(leg, _)| leg)
    }

    /// How far it is turned to port, rad.
    #[must_use]
    pub const fn turned(&self) -> f64 {
        self.stance[1]
    }

    /// The wheel as it stands and turns on a chassis at `pose`: rolling at the road's speed while it is on it, and on at the speed it left it
    /// with while it is in the air.
    #[must_use]
    pub fn seen(&self, pose: &Pose) -> Roll {
        let [drop, steer, turned, rate] = self.stance;
        let at = Pose::new(self.mount - DVec3::Y * drop, DQuat::from_rotation_y(steer));
        Roll::new([self.strut.radius, self.strut.width], pose.compose(&at), (turned, rate))
    }

    /// The leg it hangs on, from the chassis at `pose` to the wheel's middle, as a box `thick` m through: its size, m, and place.
    #[must_use]
    pub fn hung(&self, pose: &Pose, thick: f64) -> (DVec3, Pose) {
        let long = self.stance[0];
        let at = Pose::new(self.mount - DVec3::Y * (0.5 * long), DQuat::from_rotation_y(self.stance[1]));
        (DVec3::new(thick, long, thick), pose.compose(&at))
    }

    /// Puts the wheel's spring and tyre on `chassis` at `pose` moving at `(v, w)` for the coming step, over ground
    /// at height `ground` with upward normal `normal`: `steer` rad to the left if it steers, `drive` N along it, `mu` the road's peak friction.
    /// Returns the wheel's load, N.
    pub fn press(
        &mut self,
        world: &mut impl Burden,
        (chassis, pose, (v, w)): (BodyId, Pose, (DVec3, DVec3)),
        (ground, normal): (f64, DVec3),
        (steer, drive, mu): (f64, f64, f64),
    ) -> f64 {
        let at = pose.position + pose.rotation * self.mount;
        let Strut { spring, radius, tyre, .. } = self.strut;
        let squeeze = spring.2 - (at.y - ground - radius);
        let step = world.settings().step;
        let turn = match &self.leg {
            Some((_, swing)) => swing.angle.value(),
            None if self.steered => steer,
            None => 0.0,
        };
        let [_, _, turned, rate] = self.stance;
        let turned = (turned + rate * step.value()).rem_euclid(core::f64::consts::TAU);
        self.stance = [spring.2 - det::max(squeeze, self.bent), turn, turned, rate];
        if squeeze <= self.bent {
            if let Some((_, inside)) = &mut self.oleo {
                *inside = 0.0;
            }
            return 0.0;
        }
        let velocity = v + w.cross(at - pose.position);
        let load = self.bears(squeeze, -velocity.y, step);
        let ahead = pose.rotation * DVec3::new(det::cos(turn), 0.0, -det::sin(turn));
        let left = (pose.rotation * DVec3::Y).cross(ahead);
        let (along_speed, across_speed) = (velocity.dot(ahead), velocity.dot(left));
        self.stance[3] = along_speed / radius;
        let brush = Brush {
            slip_stiffness: Newtons::new(tyre.0),
            cornering_stiffness: Newtons::new(tyre.1),
            friction: [mu, mu],
            half_length: Meters::new(tyre.2),
        };
        let speeds = [MetersPerSecond::new(along_speed), MetersPerSecond::new(across_speed)];
        let slip = Slip::reading(speeds, speeds[0], MetersPerSecond::new(LOW));
        let across = if let Some((leg, swing)) = &mut self.leg {
            let level = pose.rotation.inverse() * velocity;
            let up = pose.rotation * DVec3::Y;
            let drawn = Drawn {
                ahead: MetersPerSecond::new(level.x),
                port: MetersPerSecond::new(-level.z),
                yaw: RadiansPerSecond::new(w.dot(up)),
                steer: Radians::new(steer),
            };
            let given = leg.step(swing, (&brush, Newtons::new(load), SLIDING), &drawn, step);
            // The moment about the leg, as a couple a metre to either side along the chassis.
            let along = pose.rotation * DVec3::X;
            let push = up.cross(along) * (0.5 * given.moment.value());
            world.apply_force(chassis, push, at + along);
            world.apply_force(chassis, -push, at - along);
            given.across.value()
        } else {
            brush.force(slip, Newtons::new(load), SLIDING).force[1].value()
        };
        let most = mu * load;
        let along = det::clamp(drive, -most, most);
        let total = det::hypot(along, across);
        let share = if total > most && total > 0.0 { most / total } else { 1.0 };
        let patch = DVec3::new(at.x, ground, at.z);
        world.apply_force(chassis, normal * load + (ahead * along + left * across) * share, patch);
        load
    }
}
