//! A worker taking a cab's seat and its wheel: standing before the seat a second, sitting down onto it over two
//! seconds (PER-11 (a)'s seat and law), then seated with relaxed legs, the trunk on the backrest, both hands reached
//! onto the steering wheel's rim at nine and three o'clock and following it as it turns. The wheel turns on its column
//! by a bounded drive toward the asked angle (the hands' strength); the hands follow it by the seven-joint reach, not
//! by rows (a grasp that turns the wheel is PER-10 (c)'s handwheel, `docs/decisions.md` §429). Getting in over a
//! 380 mm boarding step is not done yet (§468): the cab's floor is the ground's.

use kn_couple_person::Person;
use kn_math::{DQuat, DVec3, det};
use kn_person::body::skeleton::Side;
use kn_person::body::{Build, Layout};
use kn_person::interact::reach::Grip;
use kn_physics::{
    BodyDesc, BodyId, Drive, JointDesc, JointId, JointKind, MassProperties, Material, Pose, Shape, World,
};
use kn_units::{
    CubicMeters, KilogramMetersSquared, Kilograms, Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Radians,
};

use super::walker::SiteError;

/// The cushion's top over the floor, its front edge behind the ankles and its depth, m (PER-11 (a)'s seat).
const CUSHION_TOP: f64 = 0.42;
const FRONT: f64 = 0.12;
const DEPTH: f64 = 0.45;
/// The backrest's recline, rad (10°), and the trunk's: 5° more, so that they lean on it.
const BACK: f64 = 0.1745;
const RECLINE: f64 = BACK + 0.0873;
/// The wheel's centre from the ground point between the ankles, m (estimate: a truck's wheel over the knees).
const WHEEL_AT: DVec3 = DVec3::new(0.10, 1.00, 0.0);
/// The wheel's radius and mass.
const WHEEL_RADIUS: f64 = 0.19;
const WHEEL_MASS: f64 = 3.0;
/// The hands' most torque on the wheel, N·m (two hands' 100 N on the rim: estimate) and the servo's gain, 1/s.
const HANDS: f64 = 2.0 * 100.0 * WHEEL_RADIUS;
const SERVO: f64 = 4.0;
/// The wheel drive's damping, N·m·s/rad (estimate).
const DAMPING: f64 = 20.0;
/// Steps standing, then sitting down.
const STAND: u32 = 240;
const SIT: u32 = 480;

/// A worker at a cab's seat and wheel.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Driver {
    /// The body.
    pub person: Person,
    wheel: (BodyId, JointId),
    steps: u32,
    /// The wheel's asked angle, rad.
    pub steer: f64,
    /// The hands on the rim, left then right.
    pub hands: [bool; 2],
}

/// A box's mass properties.
fn solid(m: f64, s: DVec3) -> MassProperties {
    let i = |a: f64, b: f64| KilogramMetersSquared::new(m * (a * a + b * b) / 12.0);
    MassProperties {
        mass: Kilograms::new(m),
        inertia: [i(s.y, s.z), i(s.x, s.z), i(s.x, s.y)],
        volume: CubicMeters::new(s.x * s.y * s.z),
    }
}

impl Driver {
    /// A worker standing at `at` (the ground point between the ankles, on a level floor) with the seat behind them
    /// and the wheel ahead, facing +x, in collision group `group`.
    ///
    /// # Errors
    ///
    /// A body or joint the world refuses.
    pub fn new(world: &mut World, at: DVec3, group: u32) -> Result<Self, SiteError> {
        let person = Person::spawn(world, Layout::standing(Build::REFERENCE), Pose::at(at), DVec3::Y, group)
            .map_err(|_| SiteError)?;
        let material = Material { friction: 0.6, ..Material::CONCRETE };
        let top = at.y + CUSHION_TOP;
        let cushion = at + DVec3::new(-FRONT - 0.5 * DEPTH, CUSHION_TOP - 0.05, 0.0);
        world
            .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(DEPTH, 0.1, 0.5)), material, Pose::at(cushion)))
            .map_err(|_| SiteError)?;
        let rotation = DQuat::from_rotation_z(BACK);
        let half = DVec3::new(0.03, 0.35, 0.25);
        let foot = DVec3::new(at.x - FRONT - DEPTH, top, at.z);
        let back = foot + rotation * DVec3::new(-half.x, half.y, 0.0);
        world
            .add_body(&BodyDesc::fixed(Shape::cuboid(2.0 * half), material, Pose { position: back, rotation }))
            .map_err(|_| SiteError)?;
        // The column: a fixed post, the wheel on a hinge along +x at its end.
        let centre = at + WHEEL_AT;
        let post = world
            .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.05)), material, Pose::at(centre + DVec3::X * 0.3)))
            .map_err(|_| SiteError)?;
        world.set_group(post, group);
        let shape = Shape::Cylinder { half_length: Meters::new(0.02), radius: Meters::new(WHEEL_RADIUS) };
        let size = DVec3::new(0.04, 2.0 * WHEEL_RADIUS, 2.0 * WHEEL_RADIUS);
        let wheel = world
            .add_body(&BodyDesc::dynamic(shape, material, Pose::at(centre)).with_mass(solid(WHEEL_MASS, size)))
            .map_err(|_| SiteError)?;
        world.set_group(wheel, group);
        let mut hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
        hinge.anchor_parent = DVec3::NEG_X * 0.3;
        let column = world.add_joint(post, wheel, &hinge).map_err(|_| SiteError)?;
        Ok(Self { person, wheel: (wheel, column), steps: 0, steer: 0.0, hands: [false; 2] })
    }

    /// Whether they are seated.
    #[must_use]
    pub fn seated(&self) -> bool {
        self.steps >= STAND + SIT
    }

    /// The wheel's angle about its column, rad.
    #[must_use]
    pub fn wheel_angle(&self, world: &World) -> f64 {
        world.pose(self.wheel.0).map_or(0.0, |p| 2.0 * det::atan2(p.rotation.x, p.rotation.w))
    }

    /// Sets the drives for the next step: standing, sitting down, then seated with the hands on the rim; and the
    /// wheel's drive toward the asked angle.
    pub fn control(&mut self, world: &mut World) {
        let mut posture = if self.steps < STAND {
            self.person.standing_posture(world, DVec3::X)
        } else if self.steps < STAND + SIT {
            let share = f64::from(self.steps - STAND) / f64::from(SIT);
            self.person.sitting_posture(world, share, RECLINE)
        } else {
            self.person.seated_posture(world, RECLINE)
        };
        self.hands = [false; 2];
        if self.seated()
            && let Some(wheel) = world.pose(self.wheel.0)
        {
            let hand = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
            for (slot, (side, across)) in
                self.hands.iter_mut().zip([(Side::Left, DVec3::NEG_Z), (Side::Right, DVec3::Z)])
            {
                let grip = Grip { point: wheel.transform_point(across * WHEEL_RADIUS), hand };
                *slot = self.person.reach_posture(world, side, &grip, Radians::new(0.3), &mut posture).is_ok();
            }
        }
        self.person.hold(world, &posture);
        let rate = SERVO * (self.steer - self.wheel_angle(world));
        let torque = (DAMPING * rate).clamp(-HANDS, HANDS);
        let drive =
            Drive::Torque { torque: NewtonMeters::new(torque), damping: NewtonMeterSecondsPerRadian::new(DAMPING) };
        world.set_joint_drive(self.wheel.1, drive);
        self.steps = self.steps.saturating_add(1);
    }
}
