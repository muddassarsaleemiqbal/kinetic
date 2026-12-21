//! A cab with its seated operator: the vehicle a slab servoed along a slider (driving off and braking hard, then back),
//! its seat and steering wheel joined to it, and the operator as the reduced seated body
//! (`person-motion-interaction.md` §3.1, step 6): one rigid body of the occupant's mass on the cushion and against the
//! backrest by contact, buckled by the ECE R16 belt's two rows (`kn_couple_person::belt`), the wheel turned by a
//! bounded drive on its own hinge (the operator's hands), and the arms set onto its rim by the seven-joint reach at
//! 60 Hz for the picture (§2.2).

use kn_math::{DQuat, DVec3, det};
use kn_person::body::skeleton::Side;
use kn_person::body::{Build, Joint, Layout};
use kn_person::interact::reach::{Grip, Reached, Torso, reach};
use kn_person::motion::limb::Limb;
use kn_physics::{
    BodyDesc, BodyId, Drive, JointDesc, JointId, JointKind, MassProperties, Material, Pose, Shape, World,
};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, NewtonMeterSecondsPerRadian, NewtonMeters, Radians};

use super::deck::{Deck, Motion};
use super::walker::SiteError;

/// The cushion's top over the cab floor, m (as PER-11 (a)'s seat).
const CUSHION_TOP: f64 = 0.42;
/// The seated body's size: deep, tall, wide, m (estimate: a seated trunk and thighs as one block).
const SEATED: DVec3 = DVec3::new(0.40, 0.80, 0.40);
/// The steering wheel's radius and mass (estimate).
const WHEEL_RADIUS: f64 = 0.19;
const WHEEL_MASS: f64 = 3.0;
/// The wheel's centre ahead of the seat's centre and over the floor, m.
const WHEEL_AT: DVec3 = DVec3::new(0.45, CUSHION_TOP + 0.45, 0.0);
/// The steering: ±1.5 rad at 0.2 Hz (estimate: a slow lane change's hand-over-hand).
const STEER: (f64, f64) = (1.5, 0.2);
/// The hands' most torque on the wheel, N·m: two hands' 100 N each on its rim (estimate).
const HANDS_TORQUE: f64 = 2.0 * 100.0 * WHEEL_RADIUS;
/// The wheel's drive's damping, N·m·s/rad (estimate).
const WHEEL_DAMPING: f64 = 20.0;
/// The steps between arm solves: 60 Hz.
const ARMS_EVERY: u64 = 4;

/// A box's mass properties.
fn solid(m: f64, s: DVec3) -> MassProperties {
    let i = |a: f64, b: f64| KilogramMetersSquared::new(m * (a * a + b * b) / 12.0);
    MassProperties {
        mass: Kilograms::new(m),
        inertia: [i(s.y, s.z), i(s.x, s.z), i(s.x, s.y)],
        volume: CubicMeters::new(s.x * s.y * s.z),
    }
}

/// A cab and its operator.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Cab {
    /// The vehicle.
    pub deck: Deck,
    /// The seated operator's body.
    pub occupant: BodyId,
    wheel: (BodyId, JointId),
    belt: kn_couple_person::belt::Belt,
    arm: Limb,
    layout: Layout,
    /// The arms' last solution, left then right (none where the rim is out of reach).
    pub arms: [Option<Reached>; 2],
    /// The occupant's velocity last step, for the seat's acceleration.
    last: DVec3,
}

impl Cab {
    /// A cab at `centre` on the ground plane, its operator seated and buckled, in collision group `group`.
    ///
    /// # Errors
    ///
    /// A body or a joint the world refuses.
    pub fn new(world: &mut World, centre: DVec3, group: u32) -> Result<Self, SiteError> {
        let deck = Deck::new(world, centre, 0.5, Motion::Braking)?;
        let floor = deck.top(world);
        let o = DVec3::new(centre.x, floor, centre.z);
        let material = Material { friction: 0.6, ..Material::CONCRETE };
        let weld = |world: &mut World, shape: Shape, at: Pose, m: f64, size: DVec3| -> Result<BodyId, SiteError> {
            let body = world
                .add_body(&BodyDesc::dynamic(shape, material, at).with_mass(solid(m, size)))
                .map_err(|_| SiteError)?;
            let deck_pose = world.pose(deck.body).ok_or(SiteError)?;
            let mut desc = JointDesc::new(JointKind::Fixed, DVec3::ZERO, DVec3::ZERO, DVec3::X);
            desc.anchor_parent = deck_pose.inverse().transform_point(at.position);
            desc.frame_parent = deck_pose.rotation.inverse() * at.rotation;
            desc.frame_child = DQuat::IDENTITY;
            world.add_joint(deck.body, body, &desc).map_err(|_| SiteError)?;
            Ok(body)
        };
        let cushion_size = DVec3::new(0.45, 0.1, 0.5);
        let cushion = Pose::at(o + DVec3::new(0.0, CUSHION_TOP - 0.05, 0.0));
        weld(world, Shape::cuboid(cushion_size), cushion, 10.0, cushion_size)?;
        let back_size = DVec3::new(0.06, 0.7, 0.5);
        let back = Pose::at(o + DVec3::new(-0.225 - 0.03, CUSHION_TOP + 0.35, 0.0));
        weld(world, Shape::cuboid(back_size), back, 10.0, back_size)?;
        // The seated body, its seat on the cushion and its back 4.5 cm off the backrest.
        let seat = o + DVec3::new(0.02, CUSHION_TOP + 0.5 * SEATED.y + 0.001, 0.0);
        let occupant = world
            .add_body(
                &BodyDesc::dynamic(Shape::cuboid(SEATED), material, Pose::at(seat)).with_mass(solid(80.0, SEATED)),
            )
            .map_err(|_| SiteError)?;
        world.set_group(occupant, group);
        // The wheel: a disc on a hinge along the column, x.
        let wheel_shape =
            Shape::Cylinder { half_length: kn_units::Meters::new(0.02), radius: kn_units::Meters::new(WHEEL_RADIUS) };
        let wheel_at = o + WHEEL_AT;
        let wheel = world
            .add_body(
                &BodyDesc::dynamic(wheel_shape, material, Pose::at(wheel_at))
                    .with_mass(solid(WHEEL_MASS, DVec3::new(0.04, 2.0 * WHEEL_RADIUS, 2.0 * WHEEL_RADIUS))),
            )
            .map_err(|_| SiteError)?;
        world.set_group(wheel, group);
        let deck_pose = world.pose(deck.body).ok_or(SiteError)?;
        let mut hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
        hinge.anchor_parent = deck_pose.inverse().transform_point(wheel_at);
        let column = world.add_joint(deck.body, wheel, &hinge).map_err(|_| SiteError)?;
        let lap = seat + DVec3::new(0.5 * SEATED.x, -0.3, 0.0);
        let chest = seat + DVec3::new(0.5 * SEATED.x, 0.2, 0.0);
        let belt = kn_couple_person::belt::buckle(world, occupant, deck.body, (lap, chest), DVec3::X)
            .map_err(|_| SiteError)?;
        let layout = Layout::standing(Build::REFERENCE);
        Ok(Self {
            deck,
            occupant,
            wheel: (wheel, column),
            belt,
            arm: Limb::arm(&layout),
            layout,
            arms: [None; 2],
            last: DVec3::ZERO,
        })
    }

    /// The wheel's steering at time `t`: its asked rate, rad/s.
    fn steering(t: f64) -> f64 {
        let w = core::f64::consts::TAU * STEER.1;
        STEER.0 * w * det::cos(w * t)
    }

    /// Sets the vehicle's servo and the hands' drive on the wheel for the step at time `t`, and every fourth step
    /// solves the arms onto the rim.
    pub fn control(&mut self, world: &mut World, t: f64, step: u64) {
        self.deck.drive(world, t);
        let torque = (WHEEL_DAMPING * Self::steering(t)).clamp(-HANDS_TORQUE, HANDS_TORQUE);
        let drive = Drive::Torque {
            torque: NewtonMeters::new(torque),
            damping: NewtonMeterSecondsPerRadian::new(WHEEL_DAMPING),
        };
        world.set_joint_drive(self.wheel.1, drive);
        if step.is_multiple_of(ARMS_EVERY) {
            self.solve_arms(world);
        }
    }

    /// The arms' seven-joint reach onto the wheel's rim at nine and three o'clock, from the seated torso.
    fn solve_arms(&mut self, world: &World) {
        let (Some(body), Some(wheel)) = (world.pose(self.occupant), world.pose(self.wheel.0)) else { return };
        let joint = |j: Joint| self.layout.joint(j).map_or(DVec3::ZERO, |p| p.anchor);
        let lumbar = body.transform_point(DVec3::new(0.0, -0.2, 0.0));
        let hand = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        for (slot, (side, shoulder, across)) in self
            .arms
            .iter_mut()
            .zip([(Side::Left, Joint::ShoulderLeft, DVec3::NEG_Z), (Side::Right, Joint::ShoulderRight, DVec3::Z)])
        {
            let torso = Torso {
                rotation: body.rotation,
                lumbar,
                shoulder: lumbar + body.rotation * (joint(shoulder) - joint(Joint::Lumbar)),
            };
            let point = wheel.transform_point(across * WHEEL_RADIUS);
            *slot = reach(&self.arm, side, &torso, &Grip { point, hand }, Radians::new(0.3)).ok();
        }
    }

    /// The seat's acceleration over the last step, in the cab's axes, m/s²: what the operator rides.
    pub fn seat_acceleration(&mut self, world: &World) -> DVec3 {
        let v = world.velocity(self.occupant).map_or(DVec3::ZERO, |(v, _)| v);
        let dt = world.settings().step.value();
        let a = (v - self.last) / dt;
        self.last = v;
        a
    }

    /// The belt's two rows' pull, N.
    #[must_use]
    pub fn belt_forces(&self, world: &World) -> [f64; 2] {
        self.belt.forces(world)
    }

    /// The occupant's slide over the seat from where it was buckled, forward, m.
    #[must_use]
    pub fn slide(&self, world: &World) -> f64 {
        match (world.pose(self.occupant), world.pose(self.deck.body)) {
            (Some(o), Some(d)) => o.position.x - d.position.x - 0.02,
            _ => 0.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use kn_math::DVec3;
    use kn_physics::{Settings, World};

    use super::Cab;

    /// Through a trip out (off at 2.5 m/s² to 10 m/s, braking at 8 m/s²): the seated body stays on the seat driving
    /// off and cruising (the backrest takes it), and braking harder than the cushion's friction holds (0.6 g) the
    /// belt takes it, its webbing stretching no more than a few centimetres; the hands stay on the rim.
    #[test]
    fn rides_a_hard_stop_belted() {
        let mut world = World::new(Settings::default());
        let mut cab = Cab::new(&mut world, DVec3::ZERO, 7).expect("cab");
        let (mut belt, mut slide, mut hands) = (0.0_f64, 0.0_f64, 0);
        for k in 0..(10 * 240_u64) {
            let t = crate::time_of(k, crate::DT_COUPLED);
            cab.control(&mut world, t, k);
            world.step();
            belt = belt.max(-cab.belt_forces(&world).iter().sum::<f64>());
            slide = slide.max(cab.slide(&world).abs());
            hands = hands.max(cab.arms.iter().flatten().count());
        }
        let o = world.pose(cab.occupant).expect("pose").position;
        eprintln!("belt to {belt:.0} N, slid to {:.1} mm, hands {hands}, occupant at {o:?}", 1e3 * slide);
        assert!(belt > 100.0 && slide < 0.08 && hands == 2, "{belt} {slide} {hands}");
        assert!(o.is_finite() && o.y > 1.2);
    }
}
