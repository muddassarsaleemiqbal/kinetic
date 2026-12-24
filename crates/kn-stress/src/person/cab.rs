//! A cab with its seated operator: the vehicle a slab servoed along a slider (driving off and braking hard, then back),
//! its seat and steering wheel joined to it, the seat bolted down or on its spring ([`Suspension`]), and the operator in the seat (`kn_couple_person::occupant`,
//! `person-motion-interaction.md` §3.1, step 6): one block of their mass while the ride is calm, and all fifteen segments once
//! the belt locks or, with none on, once they are thrown, until it is calm again. The wheel is turned by a bounded drive on its
//! own hinge (the operator's hands), and the hands are set onto its rim by the seven-joint reach, at 60 Hz for the picture
//! while they are a block and every step while they are whole (§2.2).

use kn_couple_person::occupant::{Occupant, Seat};
use kn_math::{DQuat, DVec3, det};
use kn_person::body::{Build, Layout};
use kn_person::interact::reach::Grip;
use kn_physics::{
    BodyDesc, BodyId, Drive, JointDesc, JointId, JointKind, MassProperties, Material, Pose, Shape, World,
};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, NewtonMeterSecondsPerRadian, NewtonMeters, Radians};

use super::deck::{Deck, Motion};
use super::seat::Suspension;
use super::walker::SiteError;

/// The cushion's top over the cab floor under the hips, m, and how far the whole seat leans back, rad (8°).
const CUSHION_TOP: f64 = 0.37;
const LEANS: f64 = 0.14;
/// The cushion's and the backrest's size, m, and what each and the dash weighs, kg.
const CUSHION: DVec3 = DVec3::new(0.45, 0.1, 0.5);
const BACKREST: DVec3 = DVec3::new(0.06, 0.7, 0.5);
const WEIGHS: f64 = 10.0;
/// The steering wheel's radius and mass (estimate).
const WHEEL_RADIUS: f64 = 0.19;
const WHEEL_MASS: f64 = 3.0;
/// The wheel's centre ahead of the hips and over the floor, m.
const WHEEL_AT: DVec3 = DVec3::new(0.45, 0.87, 0.0);
/// The steering: ±1.5 rad at 0.2 Hz (estimate: a slow lane change's hand-over-hand).
const STEER: (f64, f64) = (1.5, 0.2);
/// The hands' most torque on the wheel, N·m: two hands' 100 N each on its rim (estimate).
const HANDS_TORQUE: f64 = 2.0 * 100.0 * WHEEL_RADIUS;
/// The wheel's drive's damping, N·m·s/rad (estimate).
const WHEEL_DAMPING: f64 = 20.0;
/// How far from their place they still reach for the wheel, m.
const REACHES: f64 = 0.15;
/// The steps between a block's arm solves: 60 Hz.
const ARMS_EVERY: u64 = 4;

/// A box's mass properties.
pub(super) fn solid(m: f64, s: DVec3) -> MassProperties {
    let i = |a: f64, b: f64| KilogramMetersSquared::new(m * (a * a + b * b) / 12.0);
    MassProperties {
        mass: Kilograms::new(m),
        inertia: [i(s.y, s.z), i(s.x, s.z), i(s.x, s.y)],
        volume: CubicMeters::new(s.x * s.y * s.z),
    }
}

/// What the cab's parts are to touch.
const PADDED: Material = Material { friction: 0.6, ..Material::CONCRETE };

/// A box of `size` at `at`, bolted to `to` if there is one.
fn fitted(world: &mut World, to: Option<BodyId>, size: DVec3, at: Pose) -> Result<BodyId, SiteError> {
    let desc = BodyDesc::dynamic(Shape::cuboid(size), PADDED, at).with_mass(solid(WEIGHS, size));
    let body = world.add_body(&desc).map_err(|_| SiteError)?;
    let Some(to) = to else { return Ok(body) };
    let from = world.pose(to).ok_or(SiteError)?.inverse().compose(&at);
    let mut desc = JointDesc::new(JointKind::Fixed, from.position, DVec3::ZERO, DVec3::X);
    (desc.frame_parent, desc.frame_child) = (from.rotation, DQuat::IDENTITY);
    world.add_joint(to, body, &desc).map_err(|_| SiteError)?;
    Ok(body)
}

/// A cab and its operator.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Cab {
    /// The vehicle.
    pub deck: Deck,
    /// The operator.
    pub operator: Occupant,
    /// The spring under its seat, if it has one.
    spring: Option<Suspension>,
    wheel: (BodyId, JointId),
    /// The hands on the rim, left then right.
    pub hands: [bool; 2],
    /// The seat's velocity last step, for its acceleration.
    last: DVec3,
}

impl Cab {
    /// A cab at `centre` on the ground plane, its operator seated and buckled, in collision group `group`.
    ///
    /// # Errors
    ///
    /// A body or a joint the world refuses.
    pub fn new(world: &mut World, centre: DVec3, group: u32) -> Result<Self, SiteError> {
        Self::driven(world, centre, group, (Motion::Braking, true, None))
    }

    /// The same moving by `motion`, the operator `belted` or not, and the seat on a spring whose dial is set to an operator
    /// of `dial` where there is one, and otherwise bolted down.
    ///
    /// # Errors
    ///
    /// As [`Self::new`]'s.
    pub fn driven(
        world: &mut World,
        centre: DVec3,
        group: u32,
        (motion, belted, dial): (Motion, bool, Option<Kilograms>),
    ) -> Result<Self, SiteError> {
        let deck = Deck::new(world, centre, 0.5, motion)?;
        let floor = deck.top(world);
        let o = DVec3::new(centre.x, floor, centre.z);
        let deck_pose = world.pose(deck.body).ok_or(SiteError)?;
        // The cushion and the backrest square to it, leaned back together.
        let hips = Pose { position: o + DVec3::Y * CUSHION_TOP, rotation: DQuat::from_rotation_z(LEANS) };
        let on = |x: f64, y: f64| hips.compose(&Pose::at(DVec3::new(x, y, 0.0)));
        let pan = fitted(world, dial.is_none().then_some(deck.body), CUSHION, on(0.225 - Seat::BEHIND, -0.05))?;
        let bears = if dial.is_some() { pan } else { deck.body };
        fitted(world, Some(bears), BACKREST, on(-Seat::BEHIND - 0.03, 0.36))?;
        // The dash behind the wheel, over the knees.
        fitted(world, Some(deck.body), DVec3::new(0.08, 0.35, 0.9), Pose::at(o + DVec3::new(0.74, 0.85, 0.0)))?;
        // The cushion's back edge hangs lowest, by its lean.
        let under = CUSHION_TOP - CUSHION.y - 0.5 * CUSHION.x * LEANS;
        let spring = match dial {
            Some(dial) => Some(Suspension::new(world, (deck.body, pan), (o, under), dial)?),
            None => None,
        };
        let hips = world.pose(bears).ok_or(SiteError)?.inverse().compose(&hips);
        let seat = Seat { cab: bears, hips, recline: Radians::new(0.0), belted };
        let operator = Occupant::new(world, seat, Layout::standing(Build::REFERENCE), group).map_err(|_| SiteError)?;
        // The wheel: a disc on a hinge along the column, x.
        let wheel_shape =
            Shape::Cylinder { half_length: kn_units::Meters::new(0.02), radius: kn_units::Meters::new(WHEEL_RADIUS) };
        let wheel_at = o + WHEEL_AT;
        let wheel = world
            .add_body(
                &BodyDesc::dynamic(wheel_shape, PADDED, Pose::at(wheel_at))
                    .with_mass(solid(WHEEL_MASS, DVec3::new(0.04, 2.0 * WHEEL_RADIUS, 2.0 * WHEEL_RADIUS))),
            )
            .map_err(|_| SiteError)?;
        world.set_group(wheel, group);
        let mut hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
        hinge.anchor_parent = deck_pose.inverse().transform_point(wheel_at);
        let column = world.add_joint(deck.body, wheel, &hinge).map_err(|_| SiteError)?;
        Ok(Self { deck, operator, spring, wheel: (wheel, column), hands: [false; 2], last: DVec3::ZERO })
    }

    /// The wheel's steering at time `t`: its asked rate, rad/s.
    fn steering(t: f64) -> f64 {
        let w = core::f64::consts::TAU * STEER.1;
        STEER.0 * w * det::cos(w * t)
    }

    /// Sets the vehicle's servo, the hands' drive on the wheel and the operator for the step at time `t`.
    pub fn control(&mut self, world: &mut World, t: f64, step: u64) {
        self.deck.drive(world, t);
        if let Some(spring) = &self.spring {
            spring.drive(world);
        }
        let torque = (WHEEL_DAMPING * Self::steering(t)).clamp(-HANDS_TORQUE, HANDS_TORQUE);
        let drive = Drive::Torque {
            torque: NewtonMeters::new(torque),
            damping: NewtonMeterSecondsPerRadian::new(WHEEL_DAMPING),
        };
        world.set_joint_drive(self.wheel.1, drive);
        // A body the world refuses leaves them as they were.
        let _ = self.operator.prepare(world);
        if self.operator.whole().is_some() || step.is_multiple_of(ARMS_EVERY) {
            // Nine and three o'clock on the rim, while they are in their seat to hold it.
            let seated = self.operator.off(world).is_some_and(|(off, _)| off.length() < REACHES);
            let grips = [DVec3::NEG_Z, DVec3::Z].map(|across| {
                let point = world.pose(self.wheel.0)?.transform_point(across * WHEEL_RADIUS);
                seated.then_some(Grip { point, hand: DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2) })
            });
            self.hands = self.operator.sit(world, grips);
        }
    }

    /// The operator takes their belt off, or puts it on.
    pub fn unbuckle(&mut self, world: &mut World) {
        let _ = self.operator.wear(world, !self.operator.seat.belted);
    }

    /// The seat's acceleration over the last step, m/s²: what the operator rides.
    pub fn seat_acceleration(&mut self, world: &World) -> DVec3 {
        let v = match (self.operator.whole(), self.operator.block()) {
            (Some(p), _) => p.centre_of_mass(world).1,
            (None, Some(b)) => world.velocity(b).map_or(DVec3::ZERO, |(v, _)| v),
            (None, None) => DVec3::ZERO,
        };
        let dt = world.settings().step.value();
        let a = (v - self.last) / dt;
        self.last = v;
        a
    }

    /// How far its seat stands over the middle of its spring's travel, m, if it has one.
    #[must_use]
    pub fn sags(&self, world: &World) -> Option<f64> {
        self.spring.map(|s| s.stands(world))
    }

    /// The belt's two rows' pull, N.
    #[must_use]
    pub fn belt_forces(&self, world: &World) -> [f64; 2] {
        self.operator.belt().map_or([0.0; 2], |b| b.forces(world))
    }

    /// The operator's slide over the seat, forward, m.
    #[must_use]
    pub fn slide(&self, world: &World) -> f64 {
        self.operator.off(world).map_or(0.0, |(off, _)| off.x)
    }
}

#[cfg(test)]
mod tests {
    use kn_math::DVec3;
    use kn_physics::{Settings, World};

    use super::Cab;

    /// Through a trip out (off at 2.5 m/s² to 10 m/s, braking at 8 m/s²): the operator stays a block driving off and cruising
    /// (the backrest takes them), and is made whole as the braking locks the belt at 0.45 g; the belt holds them within
    /// what its reel lets out (its 1 cm of slack and the 25 mm a locked one may pay out) and the hands stay on the rim; at rest again they are a block.
    #[test]
    fn rides_a_hard_stop_belted() {
        let mut world = World::new(Settings::default());
        let mut cab = Cab::new(&mut world, DVec3::ZERO, 7).expect("cab");
        let (mut belt, mut slide, mut hands, mut whole) = (0.0_f64, 0.0_f64, 2, Vec::new());
        for k in 0..(11 * 240_u64) {
            let t = crate::time_of(k, crate::DT_COUPLED);
            cab.control(&mut world, t, k);
            world.step();
            belt = belt.max(-cab.belt_forces(&world).iter().sum::<f64>());
            slide = slide.max(cab.slide(&world).abs());
            hands = hands.min(cab.hands.iter().filter(|h| **h).count());
            if cab.operator.whole().is_some() {
                whole.push(t);
            }
        }
        let (first, last) = (whole[0], whole[whole.len() - 1]);
        eprintln!(
            "belt to {belt:.0} N, slid to {:.1} mm, hands {hands}, whole from {first:.2} to {last:.2} s",
            1e3 * slide
        );
        assert!(belt > 50.0 && slide < 0.035 && hands == 2, "{belt} {slide} {hands}");
        assert!(cab.operator.changes() == 1 && first > 6.0 && last < 10.5, "{first} {last}");
    }
}
