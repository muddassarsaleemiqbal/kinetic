//! Working a handle: a jack's, a spanner's, a pump's (`person-motion-interaction.md` §3.4; decisions §1215).
//!
//! The hands take hold of the handle and go where it goes; what moves it is a push that the person asks of their arms, as much as keeps the handle at the pace asked
//! for, up to what they will give. A stiffer handle is worked slower, and one too stiff stands.
//!
//! The handle pushes back. Pressed down at arm's length ahead, it would lift the person's heels: `W x = F_y d − F_h h` about the centre of pressure, so the standing law's
//! equilibrium is moved by `x`, and the body leans over the handle as far as the push needs, as it leans into a push at a tailgate ([`crate::brace`]).

use core::f64::consts::FRAC_PI_2;

use kn_math::{DQuat, DVec3, det};
use kn_person_balance::lipm::{G, Stance};
use kn_person_body::skeleton::Side;
use kn_person_interact::reach::Grip;
use kn_physics::{BodyId, World};

use crate::hands::Grasp;
use crate::hold::Posture;
use crate::rig::Person;
use crate::stoop::AtWork;

/// How near its grip a hand closes, m, and a hand's grasp at most, N along each axis (estimates).
const CLOSES: f64 = 0.03;
const GRASP: f64 = 400.0;
/// The push's share of its most for each m/s the handle is slow, and how fast it grows by as much again, 1/s (estimates: a push is full in a second).
const PACE: f64 = 1.0;
const GROWS: f64 = 2.5;
/// How fast the body leans over its work, Hz, and the furthest, m ([`crate::brace`]'s).
const LEANS: f64 = 2.0;
const FAR: f64 = 0.16;
/// The furthest it leans back from what it lifts, m: no further than it comes back from by itself if the load is gone (an estimate, the heel being 0.06 behind the ankle).
const BACK: f64 = 0.08;
/// And to one side: both feet stay on the ground (an estimate).
const ASIDE: f64 = 0.07;

/// What a person asks of a handle this step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ask {
    /// The way the hands should go, a unit vector, world.
    pub along: DVec3,
    /// How fast, m/s.
    pub pace: f64,
    /// The most that both together push with, N.
    pub most: f64,
}

/// A person's hands at a handle.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Haul {
    /// The handle.
    pub handle: BodyId,
    /// Where the left and the right hand take it, in its frame, where that hand does.
    pub grips: [Option<DVec3>; 2],
    grasps: [Option<Grasp>; 2],
    /// The push so far as it has grown, and as it is given, N.
    grown: f64,
    given: f64,
}

impl Haul {
    /// Hands that will take `handle` at `grips`.
    #[must_use]
    pub const fn new(handle: BodyId, grips: [Option<DVec3>; 2]) -> Self {
        Self { handle, grips, grasps: [None; 2], grown: 0.0, given: 0.0 }
    }

    /// Whether every hand that is to hold it does.
    #[must_use]
    pub fn held(&self) -> bool {
        self.grips.iter().zip(&self.grasps).all(|(g, h)| g.is_none() || h.is_some())
    }

    /// What the person pushes with, N.
    #[must_use]
    pub const fn push(&self) -> f64 {
        self.given
    }

    /// Lets go, and comes back upright, a step at a time.
    pub fn let_go(&mut self, world: &mut World, person: &mut Person, heading: DVec3) {
        for grasp in self.grasps.iter_mut().filter_map(Option::take) {
            grasp.release(world);
        }
        (self.grown, self.given) = (0.0, 0.0);
        person.lean_over(world, heading, &[None; 2]);
    }

    /// The hands' step before the world's: they reach for the handle, close on it, and once all hold it, work it as `ask` says, by `posture`'s arms. `person` faces `heading`.
    pub fn step(
        &mut self,
        world: &mut World,
        person: &mut Person,
        heading: DVec3,
        ask: Option<Ask>,
        posture: &mut Posture,
    ) {
        let Some(handle) = world.pose(self.handle) else { return };
        let mut hands = AtWork { free: self.grasps.map(|g| g.is_none()), ..AtWork::default() };
        let sides = [Side::Left, Side::Right];
        for (((side, grip), grasp), to) in sides.into_iter().zip(self.grips).zip(&mut self.grasps).zip(&mut hands.grips)
        {
            let Some(at) = grip.map(|g| handle.transform_point(g)) else { continue };
            // The palm down on a bar that lies across, the hand in line with the arm.
            let down = person.torso(world, side).map_or(FRAC_PI_2, |t| {
                let way = at - t.shoulder;
                det::atan2(way.dot(heading), -way.y).clamp(0.0, FRAC_PI_2)
            });
            *to = Some(Grip { point: at, hand: person.turned() * DQuat::from_rotation_z(down) });
            if grasp.is_none() && person.grip_point(world, side).is_some_and(|p| (p - at).length() < CLOSES) {
                *grasp = person.grasp(world, side, self.handle, at, [GRASP; 3]).ok();
            }
        }
        person.work(world, &hands, posture);
        let Some(ask) = ask.filter(|_| self.held()) else {
            (self.grown, self.given) = (0.0, 0.0);
            person.lean_over(world, heading, &[None; 2]);
            return;
        };
        let held = self.grasps.map(|g| g.and_then(|g| g.load(world, 0.0)).map(|(at, _)| at));
        let count = held.iter().flatten().fold(0.0, |n, _| n + 1.0);
        let rate = world.velocity(self.handle).map_or(0.0, |(v, w)| {
            let each = held.iter().flatten().map(|&at| (v + w.cross(at - handle.position)).dot(ask.along));
            each.sum::<f64>() / f64::max(count, 1.0)
        });
        let slow = PACE * ask.most * (ask.pace - rate);
        self.grown = det::clamp(self.grown + slow * GROWS * world.settings().step.value(), 0.0, ask.most);
        self.given = det::clamp(self.grown + slow, 0.0, ask.most);
        posture.hands = held.map(|at| at.map(|at| (at, -ask.along * (self.given / count))));
        person.lean_over(world, heading, &posture.hands);
    }
}

impl Person {
    /// Leans as far over the feet as the `loads` on the hands (each its point and its force on the hand, world) need, from the next step on.
    pub(crate) fn lean_over<'a>(
        &mut self,
        world: &World,
        heading: DVec3,
        loads: impl IntoIterator<Item = &'a Option<(DVec3, DVec3)>>,
    ) {
        let weight = (Stance::of(&self.layout).mass.value() + self.carried_mass()) * G;
        let Some(mid) = self.ankles(world).filter(|_| weight > 0.0) else { return };
        let ground = 0.5 * (self.ground_height(world, 0) + self.ground_height(world, 1));
        let across = DVec3::Y.cross(heading);
        let mut want = [0.0; 2];
        for (at, f) in loads.into_iter().flatten() {
            for (want, way) in want.iter_mut().zip([heading, across]) {
                *want += (f.y * (*at - mid).dot(way) - f.dot(way) * (at.y - ground)) / weight;
            }
        }
        let k = 1.0 - det::exp(-core::f64::consts::TAU * LEANS * world.settings().step.value());
        let [ahead, aside] = want;
        self.brace_across += (det::clamp(aside, -ASIDE, ASIDE) - self.brace_across) * k;
        let want = det::clamp(ahead, -BACK, FAR);
        self.brace += (want - self.brace) * k;
    }
}
