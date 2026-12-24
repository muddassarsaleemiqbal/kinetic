//! A long tool in both hands: a shovel, a pick, a rake (`person-motion-interaction.md` §3.4; decisions §1217).
//!
//! Each hand takes the shaft at its place and pulls it toward where the stroke has it, with what the tool weighs there, which somebody who wields it knows, and more the further it is behind,
//! up to a hand's strength. What the tool resists goes back through the hands. The upper hand turns the shaft as well, so that the tool's face stays level across. A boot may press on it too: that
//! weight is then the tool's and no longer the ground's.
//!
//! The body leans as all of that needs ([`crate::haul`]).

use kn_math::{DVec3, det};
use kn_person_balance::lipm::{G, Stance};
use kn_person_body::Segment;
use kn_person_body::skeleton::Side;
use kn_person_interact::reach::Grip;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, RowSide, World};

use crate::hands::Grasp;
use crate::hold::Posture;
use crate::rig::{Person, SpawnError};
use crate::stoop::AtWork;

/// How near its place on the shaft a hand closes, m, and its grasp at most, N along each axis (estimates).
const CLOSES: f64 = 0.04;
const GRASP: f64 = 400.0;
/// How a hand's pull grows with how far it is behind, N/m, with how much slower it goes, N·s/m, and with how long, 1/s; and its most, N (estimates).
const STIFF: f64 = 700.0;
const DAMPS: f64 = 130.0;
const GROWS: f64 = 0.4;
const MOST: f64 = 250.0;
/// The most of it that has grown so: more would fling the tool as whatever held it lets go, N (an estimate).
const HELD: f64 = 120.0;
/// How soon they let go of it once the tool is past its mark, s (an estimate: a quick correction's time).
const LETS_GO: f64 = 0.1;
/// And how much faster than they mean it goes for them to let go of it as soon as that, m/s (an estimate).
const RUNS: f64 = 0.3;
/// What two hands turn a shaft with, N·m, and how fast they close on it, 1/s (estimates).
const TWIST: f64 = 15.0;
const CLOSE: f64 = 10.0;

/// Where a stroke has a tool now, and what a boot does to it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stroke {
    /// Where the upper and the lower hand should be, world, and how fast they should go, m/s.
    pub to: [(DVec3, DVec3); 2],
    /// What the tool weighs in each hand when it is only carried, N, up.
    pub weighs: [f64; 2],
    /// The way across the tool's face, a unit vector in the tool's frame, which stays level.
    pub across: DVec3,
    /// A boot's place on the tool, world, the way it presses, how hard at most, N, and how fast it goes, m/s.
    pub boot: Option<(DVec3, DVec3, f64, f64)>,
}

/// A tool in both of a person's hands.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wield {
    /// The tool.
    pub tool: BodyId,
    /// Where on it the upper hand, the right one, and the lower one hold, in its frame.
    pub holds: [DVec3; 2],
    grasps: [Option<Grasp>; 2],
    /// The hands' turn and the boot's press.
    rows: Option<[ExternalRowId; 2]>,
    /// What the hands pull beyond the spring of how far they are behind, N, world.
    grown: [DVec3; 2],
}

impl Wield {
    /// Hands that will take `tool` at `holds`.
    #[must_use]
    pub const fn new(tool: BodyId, holds: [DVec3; 2]) -> Self {
        Self { tool, holds, grasps: [None; 2], rows: None, grown: [DVec3::ZERO; 2] }
    }

    /// Whether both hands have it.
    #[must_use]
    pub fn held(&self) -> bool {
        self.grasps.iter().all(Option::is_some)
    }

    /// How far the further of the hands is from where it should be, m.
    #[must_use]
    pub fn behind(&self, world: &World, to: [DVec3; 2]) -> f64 {
        let Some(pose) = world.pose(self.tool) else { return 0.0 };
        self.holds
            .iter()
            .zip(to)
            .fold(0.0, |most, (hold, to)| f64::max(most, (to - pose.transform_point(*hold)).length()))
    }

    /// The hands' pulls on the tool over the last step, the upper one's and the lower one's, and the boot's press, N.
    #[must_use]
    pub fn forces(&self, world: &World) -> ([DVec3; 2], f64) {
        let boot = self.rows.and_then(|[_, boot]| world.external_row_force(boot)).unwrap_or(0.0);
        (self.grasps.map(|g| g.map_or(DVec3::ZERO, |g| -g.force(world))), boot)
    }

    /// The hands' step before the world's: they reach for the tool, close on it, and once both have it, take it along `stroke`, by `posture`'s arms. `person` faces `heading`.
    ///
    /// # Errors
    ///
    /// A row the world refuses.
    pub fn step(
        &mut self,
        world: &mut World,
        person: &mut Person,
        heading: DVec3,
        stroke: Option<&Stroke>,
        posture: &mut Posture,
    ) -> Result<(), SpawnError> {
        let pose = world.pose(self.tool).ok_or(SpawnError::Body)?;
        let shaft = pose.transform_point(self.holds[0]) - pose.transform_point(self.holds[1]);
        let mut hands = AtWork { free: [true; 2], ..AtWork::default() };
        // They close together: one alone would drag it off.
        let sides = [Side::Right, Side::Left];
        let near = sides.into_iter().zip(self.holds).all(|(side, hold)| {
            person.grip_point(world, side).is_some_and(|p| (p - pose.transform_point(hold)).length() < CLOSES)
        });
        // The upper hand is the right one; hands go left then right.
        for (k, side) in [(0, Side::Right), (1, Side::Left)] {
            let (Some(&hold), Some(grasp)) = (self.holds.get(k), self.grasps.get_mut(k)) else { continue };
            let at = pose.transform_point(hold);
            // Fingers round the shaft, the forearm in line with the reach.
            let down = person.torso(world, side).map_or(0.0, |t| {
                let way = at - t.shoulder;
                det::atan2(way.dot(heading), -way.y)
            });
            let hand = person.turned() * kn_math::DQuat::from_rotation_z(det::clamp(down, 0.0, 1.6));
            if grasp.is_none() && near {
                *grasp = person.grasp(world, side, self.tool, at, [GRASP; 3]).ok();
            }
            if let (Some(toward), Some(on)) = (hands.toward.get_mut(1 - k), stroke) {
                *toward = on.to.get(k).map(|(to, _)| *to).filter(|_| grasp.is_some());
            }
            if let (Some(to), Some(free)) = (hands.grips.get_mut(1 - k), hands.free.get_mut(1 - k)) {
                (*to, *free) = (Some(Grip { point: at, hand }), grasp.is_none());
            }
        }
        let stroke = stroke.filter(|_| self.held());
        let mut loads = [None; 2];
        let mut boot = None;
        if let Some(stroke) = stroke {
            let (v, w) = world.velocity(self.tool).unwrap_or_default();
            let step = world.settings().step.value();
            for k in 0..2 {
                let (Some(&hold), Some(&(to, pace)), Some(&weighs), Some(grown)) =
                    (self.holds.get(k), stroke.to.get(k), stroke.weighs.get(k), self.grown.get_mut(k))
                else {
                    continue;
                };
                let at = pose.transform_point(hold);
                let behind = to - at;
                let pull = behind * STIFF + (pace - v - w.cross(at - pose.position)) * DAMPS;
                // And as the tool comes loose and runs ahead of them: what grew against the ground would throw it.
                let runs = (v + w.cross(at - pose.position) - pace).dot(grown.normalize_or_zero()).max(0.0);
                *grown *= (1.0 - step / LETS_GO * runs / RUNS).max(0.0);
                // Past its mark they let go of what has grown the other way: held on to, it swung the tool to and fro, wider each time (§1270).
                if grown.dot(behind) < 0.0 {
                    *grown *= (1.0 - step / LETS_GO).max(0.0);
                }
                *grown = (*grown + behind * (STIFF * GROWS * step)).clamp_length_max(HELD);
                let force = (pull + *grown).clamp_length_max(MOST) + DVec3::Y * weighs;
                if let Some(load) = loads.get_mut(1 - k) {
                    *load = Some((at, -force));
                }
            }
            boot = stroke
                .boot
                .map(|(at, way, most, pace)| (at, way, person.stands_on(world, heading, (at, -way), most), pace));
        } else {
            self.grown = [DVec3::ZERO; 2];
        }
        self.turn(world, person, (shaft, pose.rotation), stroke, boot)?;
        hands.loads = loads;
        person.work(world, &hands, posture);
        // Over the boot's place before the weight goes on it.
        let weight = stroke.and_then(|s| s.boot).map(|(at, way, most, _)| (at, -way * most));
        // They lean by what they feel, not by what they mean to pull with.
        let felt = [1, 0]
            .map(|k| self.grasps.get(k).copied().flatten().and_then(|g| Some((g.load(world, 0.0)?.0, g.force(world)))));
        person.lean_over(world, heading, felt.iter().chain([&weight]));
        Ok(())
    }

    /// The hands' turn on the shaft, level across, and the boot's press.
    fn turn(
        &mut self,
        world: &mut World,
        person: &Person,
        (shaft, turned): (DVec3, kn_math::DQuat),
        stroke: Option<&Stroke>,
        boot: Option<(DVec3, DVec3, f64, f64)>,
    ) -> Result<(), SpawnError> {
        let tool = self.tool;
        let hand = person.body(Segment::HandRight).ok_or(SpawnError::Body)?;
        let pelvis = person.body(Segment::Pelvis).ok_or(SpawnError::Body)?;
        let up = shaft.normalize_or(DVec3::Y);
        let at = world.pose(tool).ok_or(SpawnError::Body)?.position;
        let turns = |body, moment| RowSide::Body { body, force: DVec3::ZERO, point: at, moment };
        let (point, way, most, pace) = boot.unwrap_or((at, -up, 0.0, 0.0));
        let presses = |body, force| RowSide::Body { body, force, point, moment: DVec3::ZERO };
        let sides = [[turns(tool, up), turns(hand, -up)], [presses(tool, way), presses(pelvis, -way)]];
        let none = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        let rows = match self.rows {
            Some(rows) => rows,
            None => {
                let mut add = |s: &[RowSide]| world.add_external_row(s, none).map_err(|_| SpawnError::Joint);
                *self.rows.insert([add(&sides[0])?, add(&sides[1])?])
            }
        };
        // Level across: the face's own way across has no height.
        let level = stroke.map_or(0.0, |s| {
            let across = turned * s.across;
            let flat = up.cross(DVec3::Y).normalize_or_zero();
            let flat = if flat.dot(across) < 0.0 { -flat } else { flat };
            across.cross(flat).dot(up)
        });
        let kinds = [
            ExternalKind::Bounded { cap: if stroke.is_some() { TWIST } else { 0.0 }, slope: 0.0, rate: CLOSE * level },
            ExternalKind::Resist { cap: most, rate: pace },
        ];
        for ((row, sides), kind) in rows.into_iter().zip(&sides).zip(kinds) {
            if !(world.set_external_row_sides(row, sides) && world.set_external_row(row, kind)) {
                return Err(SpawnError::Joint);
            }
        }
        Ok(())
    }
}

impl Person {
    /// How much of `most` N a boot can take off the feet at `at` and get back the way `back`, for how far the body has leaned over it: with more they would tip.
    fn stands_on(&self, world: &World, heading: DVec3, (at, back): (DVec3, DVec3), most: f64) -> f64 {
        let stance = Stance::of(&self.layout);
        let Some(mid) = self.ankles(world) else { return 0.0 };
        let ground = 0.5 * (self.ground_height(world, 0) + self.ground_height(world, 1));
        let turns = back.y * (at - mid).dot(heading) - back.dot(heading) * (at.y - ground);
        let leaned = (self.centre_of_mass(world).0 - mid).dot(heading) - stance.lead.value();
        if turns > 0.0 { det::clamp(stance.mass.value() * G * leaned / turns, 0.0, most) } else { most }
    }
}
