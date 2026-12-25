//! A rail across a truck bed at the height of the hands, and a rider's hold on it (P2's ±3 m/s², `docs/decisions.md`
//! §636): nobody stands free on a bed that drives off and brakes at 0.3 g.

use kn_couple_person::hands::Grasp;
use kn_couple_person::{Person, Posture};
use kn_math::{DQuat, DVec3};
use kn_person::body::skeleton::Side;
use kn_person::interact::reach::Grip;
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, Material, Pose, Shape, World};
use kn_units::Radians;

use super::deck::facing_turn;
use super::walker::SiteError;

/// The rail's height over the bed and its distance ahead of the rider's ankles, m (estimate, §636): ISO 14122-3's
/// 1.1 m guard rail, a bent arm's reach off.
const HEIGHT: f64 = 1.1;
const AHEAD: f64 = 0.33;
/// Half its length, its bar's radius and its posts' half thickness, m (estimates, §636).
const HALF: f64 = 0.45;
const RADIUS: f64 = 0.02;
const POST: f64 = 0.025;
/// Each hand from the middle, m: a shoulder's width.
const HANDS: f64 = 0.22;
/// Each grasp row's cap, N (as PER-10's lever, twice over: two hands braced).
const GRASP_CAP: f64 = 300.0;
/// How near its place a hand closes on the rail, m (estimate, §636).
const CLOSES: f64 = 0.03;
/// The rider's lean of the trunk to reach it at the most, rad.
const LEAN: f64 = 0.3;

/// A rail on a bed.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Rail {
    /// Its bar and two posts.
    pub bodies: [BodyId; 3],
    grasps: [Option<Grasp>; 2],
}

/// Whether `person`'s hand has come to its grip `at`.
fn comes_to(world: &World, person: &Person, at: &(Side, Grip)) -> bool {
    person.grip_point(world, at.0).is_some_and(|p| (p - at.1.point).length() < CLOSES)
}

impl Rail {
    /// A rail fixed on `bed` (its top `top` up, world) across the way `facing` of a rider standing at `at`, which their
    /// collision group `group` passes through as the hands close on it.
    ///
    /// # Errors
    ///
    /// A body or joint the world refuses.
    pub fn new(
        world: &mut World,
        (bed, top): (BodyId, f64),
        (at, facing): (DVec3, DVec3),
        group: u32,
    ) -> Result<Self, SiteError> {
        let turn = facing_turn(facing);
        let foot = (at + facing * AHEAD).with_y(top);
        let bed_at = world.pose(bed).ok_or(SiteError)?;
        let fix = |world: &mut World, shape: Shape, place: DVec3| {
            let pose = Pose::new(foot + turn * place, turn);
            let part = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose)).map_err(|_| SiteError)?;
            world.set_group(part, group);
            let parent = bed_at.inverse().compose(&pose);
            let mut desc = JointDesc::new(JointKind::Fixed, parent.position, DVec3::ZERO, DVec3::X);
            desc.frame_parent = parent.rotation;
            desc.frame_child = DQuat::IDENTITY;
            world.add_joint(bed, part, &desc).map_err(|_| SiteError)?;
            Ok(part)
        };
        let bar = Shape::cuboid(DVec3::new(2.0 * RADIUS, 2.0 * RADIUS, 2.0 * HALF));
        let post = Shape::cuboid(DVec3::new(2.0 * POST, HEIGHT - RADIUS, 2.0 * POST));
        let up = 0.5 * (HEIGHT - RADIUS);
        let bodies = [
            fix(world, bar, DVec3::Y * HEIGHT)?,
            fix(world, post, DVec3::new(0.0, up, -HALF + POST))?,
            fix(world, post, DVec3::new(0.0, up, HALF - POST))?,
        ];
        Ok(Self { bodies, grasps: [None; 2] })
    }

    /// Where the hands go on it, left then right, for a rider facing `facing`.
    fn grips(&self, world: &World, facing: DVec3) -> Option<[(Side, Grip); 2]> {
        let [bar, ..] = self.bodies;
        let middle = world.pose(bar)?.position;
        let turn = facing_turn(facing);
        let hand = turn * DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        let right = turn * DVec3::Z * HANDS;
        Some([(Side::Left, middle - right), (Side::Right, middle + right)].map(|(s, point)| (s, Grip { point, hand })))
    }

    /// Reaches `person`'s hands to the rail in `posture`, and has the hands that hold it carry what the feet on the bed
    /// (its top `top` up) cannot. Whether one has come to it and is still to take hold ([`Rail::take_hold`]).
    #[must_use]
    pub fn reach(
        &self,
        world: &World,
        person: &mut Person,
        (facing, top): (DVec3, f64),
        posture: &mut Posture,
    ) -> bool {
        let Some(grips) = self.grips(world, facing) else { return false };
        for (side, grip) in &grips {
            let _ = person.reach_posture(world, *side, grip, Radians::new(LEAN), posture);
        }
        if grips.iter().zip(&self.grasps).any(|(at, held)| held.is_none() && comes_to(world, person, at)) {
            return true;
        }
        posture.hands = person.hold_on(world, facing, &self.grasps, top);
        false
    }

    /// Takes hold with each of `person`'s hands that has come to the rail, and has them carry their part in `posture`.
    pub fn take_hold(
        &mut self,
        world: &mut World,
        person: &mut Person,
        (facing, top): (DVec3, f64),
        posture: &mut Posture,
    ) {
        let Some(grips) = self.grips(world, facing) else { return };
        let [bar, ..] = self.bodies;
        for (at, held) in grips.iter().zip(&mut self.grasps) {
            if held.is_none() && comes_to(world, person, at) {
                *held = person.grasp(world, at.0, bar, at.1.point, [GRASP_CAP; 3]).ok();
            }
        }
        posture.hands = person.hold_on(world, facing, &self.grasps, top);
    }

    /// Lets go of the rail.
    pub fn let_go(&mut self, world: &mut World) {
        for g in &mut self.grasps {
            if let Some(g) = g.take() {
                g.release(world);
            }
        }
    }
}
