//! Climbing a ladder in the world (`person-motion-interaction.md` §3.2, PER-12; `docs/decisions.md` §447).
//!
//! `kn-person-interact`'s reduced climber says which limb holds which rung, which one moves and when: the feet stepping
//! on from the ground, then three points of contact, one limb at a time, a hand letting go only while the other alone
//! carries the pull within its cap with a margin, a broken rung releasing what it held. Here the fifteen bodies follow
//! it:
//!
//! - **Holds.** A holding hand is held to its rung by the grasp's three capped rows ([`crate::hands`]), at the hand's
//!   pull-off cap (dry, wet or icy, with or without the assist); a holding foot by the same rows from the ball of the
//!   foot to the rung's top, capped at [`FOOT_CAP`] and [`FOOT_UP`]. A limb that lets go drops its rows; one that
//!   arrives takes new rows at its rung, starting from where it stands, so it closes on the rung over about 0.1 s.
//! - **A moving limb** follows a path from where it let go to its new rung: a minimum-jerk path along the ladder
//!   (Flash & Hogan 1985), bowed [`OUT`] away from it at the middle, over the move's time, as much slower as the law
//!   slows its move near a hand's cap. A hand's arm is set by the corrected free reach ([`Person::free_reach_posture`]),
//!   a foot's leg by the leg's two-link solution on the swing's gains. The law's move ends only once the limb is at its
//!   rung.
//! - **A ladder that moves** (on a swaying crane, a boat, a truck) is followed: the rungs' line, the moving limb's path and
//!   the hips' place are carried with rung 0's body each step, and the body hangs on by its holds (§638).
//! - **The body** ([`body`]) is given one place between the rungs, and every holding limb is solved from it.

use kn_math::{DQuat, DVec3, det};
use kn_person_body::skeleton::Side;
use kn_person_body::{Joint, Segment};
use kn_person_interact::climb::{Climber, Conditions, MOVE};
use kn_person_interact::grip::pull_off;
use kn_person_interact::reach::Grip;
use kn_physics::{BodyId, World};
use kn_units::{Meters, Radians, Seconds};

use crate::hands::{Grasp, held};
use crate::hold::Posture;
use crate::rig::{Person, SpawnError};
use crate::step::minimum_jerk;

mod body;

use body::hands;

/// Each hand's grip from the ladder's middle, m (estimate, §447): a 0.4 m wide ladder held near its stiles.
const HAND_APART: f64 = 0.15;
/// Each foot's hold from the ladder's middle, m (estimate, §447).
const FOOT_APART: f64 = 0.10;
/// The ball of the foot ahead of the ankle, over the sole's length ahead of it (estimate, §447).
const BALL: f64 = 0.6;
/// How far a moving limb's path bows out from the ladder at its middle, m (estimate, §447).
const OUT: f64 = 0.08;
/// A foot's hold on a rung, each axis, N (estimate, §447): the body's weight and a half.
const FOOT_CAP: f64 = 1200.0;
/// A foot's hold on a rung upward, N (estimate, §447): the rung bears the foot by contact, so up it holds what the leg
/// pushes, about three body weights (a landing's peak, which a push off a rung does not pass).
const FOOT_UP: f64 = 2400.0;
/// How near its rung a limb that has waited [`LATEST`] must be to take it, m (estimate, §447): the hand's last
/// closing on a rung it is near, over its palm's width and a half.
const NEAR_ENOUGH: f64 = 0.2;
/// The least time of a hand's path to its rung, s (estimate, §447): about a reach's time to a target 0.3–0.4 m away
/// (Fitts' law at a rung's width; the reduced climber's 0.15 s is its plan at ease).
const HAND_PATH: f64 = 0.25;
/// The least time of a foot's path to its rung, s (estimate, §447).
const FOOT_PATH: f64 = 0.2;
/// How near its rung a moving limb must come before it takes hold, m (estimate, §447).
const ARRIVED: f64 = 0.10;
/// The longest a limb waits at the end of its path before it starts the path again, s (estimate, §447).
const LATEST: f64 = 0.5;

/// A ladder in the world: its rungs, 0 the lowest.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Ladder {
    /// The rungs' bodies.
    pub rungs: Vec<BodyId>,
    /// Rung 0's centre, world.
    pub bottom: DVec3,
    /// From the climber toward the ladder, horizontal, unit.
    pub toward: DVec3,
    /// The rungs' pitch.
    pub pitch: Meters,
    /// The rungs' radius.
    pub radius: Meters,
}

impl Ladder {
    /// To the climber's right, across the ladder.
    fn right(&self) -> DVec3 {
        self.toward.cross(DVec3::Y)
    }

    /// Rung `k`'s centre, world.
    fn centre(&self, k: u32) -> DVec3 {
        self.bottom + DVec3::Y * (self.pitch.value() * f64::from(k))
    }

    /// Where limb `limb` (the climber's order: right hand, right foot, left hand, left foot) holds rung `k`, world.
    fn hold_at(&self, limb: usize, k: u32) -> DVec3 {
        let side = if limb < 2 { 1.0 } else { -1.0 };
        if is_hand(limb) {
            self.centre(k) + self.right() * (side * HAND_APART)
        } else {
            self.centre(k) + DVec3::Y * self.radius.value() + self.right() * (side * FOOT_APART)
        }
    }

    /// Rung `k`'s body.
    fn rung(&self, k: u32) -> Option<BodyId> {
        self.rungs.get(usize::try_from(k).ok()?).copied()
    }
}

/// Whether limb `limb` is a hand.
fn is_hand(limb: usize) -> bool {
    limb == 0 || limb == 2
}

/// Limb `limb`'s side.
fn side_of(limb: usize) -> Side {
    if limb < 2 { Side::Right } else { Side::Left }
}

/// Limb `limb`'s foot (for a foot).
fn foot_of(limb: usize) -> Segment {
    if limb < 2 { Segment::FootRight } else { Segment::FootLeft }
}

/// A limb on its way to a new rung.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Move {
    limb: usize,
    from: DVec3,
    /// The path's time, s.
    total: f64,
    /// The time on it so far, s.
    elapsed: f64,
}

/// A climb under way: the ladder, the reduced climber driving it, and the holds in the world.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Climbing {
    /// The ladder.
    pub ladder: Ladder,
    /// The reduced climber.
    pub law: Climber,
    /// The rungs' conditions and the gust.
    pub conditions: Conditions,
    /// Each limb's rows on its rung, in the climber's order.
    pub holds: [Option<Grasp>; 4],
    moving: Option<Move>,
    /// The ball of each foot, left then right, in the foot's frame.
    balls: [DVec3; 2],
    /// The ankle from the ball of the foot, in the foot's frame.
    heel: DVec3,
    /// The hips' target height, world.
    height: f64,
    /// The ladder's bottom and the way toward it, in rung 0's body's frame.
    mount: (DVec3, DVec3),
    /// How long the moving limb has waited at the end of its move, s.
    waited: f64,
    /// Each arm's last reached joints (shoulder, elbow, wrist), left then right.
    arms: [[DQuat; 3]; 2],
}

impl Climbing {
    /// The limbs holding rows in the world.
    #[must_use]
    pub fn holding(&self) -> usize {
        self.holds.iter().filter(|h| h.is_some()).count()
    }

    /// Breaks rung `k`: the climber's law releases what it held (and with the assist re-grips below); the rows follow
    /// at the next [`Person::climbing_posture`].
    pub fn break_rung(&mut self, k: u32) {
        self.law.break_rung(k, &self.conditions);
    }

    /// Every limb lets go: the climb is over.
    pub fn let_go(&mut self, world: &mut World) {
        for grasp in self.holds.iter_mut().filter_map(Option::take) {
            grasp.release(world);
        }
        (self.law.holds, self.law.moving, self.moving) = ([None; 4], None, None);
    }

    /// Carries the rungs' line, the moving limb's path and the hips' place along with rung 0's body, where it has moved
    /// since the last step.
    fn follow_ladder(&mut self, world: &World) {
        let Some(base) = self.ladder.rung(0).and_then(|b| world.pose(b)) else { return };
        let (bottom, toward) = self.mount;
        let bottom = base.transform_point(bottom);
        let moved = bottom - self.ladder.bottom;
        self.ladder.bottom = bottom;
        self.ladder.toward = (base.rotation * toward).with_y(0.0).normalize_or(self.ladder.toward);
        self.height += moved.y;
        if let Some(m) = self.moving.as_mut() {
            m.from += moved;
        }
    }

    /// The caps of limb `limb`'s rows, N.
    fn caps(&self, limb: usize) -> [f64; 3] {
        if is_hand(limb) {
            [pull_off(1.0, self.conditions.wet, self.conditions.assist).value(); 3]
        } else {
            [FOOT_CAP, FOOT_UP, FOOT_CAP]
        }
    }
}

impl Person {
    /// Takes hold of `ladder` at its foot, the hands on rung 5 and the feet on rung 0, as the reduced climber starts.
    ///
    /// # Errors
    ///
    /// A rung, a hand or a foot the world does not have.
    pub fn grip_ladder(
        &self,
        world: &mut World,
        ladder: Ladder,
        conditions: Conditions,
    ) -> Result<Climbing, SpawnError> {
        let rungs = u32::try_from(ladder.rungs.len()).map_err(|_| SpawnError::Body)?;
        let law = Climber::mounting(ladder.pitch, rungs);
        let mut balls = [DVec3::ZERO; 2];
        let (length, _) = self.layout.sole();
        let ahead = BALL * (length.value() - self.layout.heel_behind_ankle().value());
        let lift = self.layout.joint(Joint::AnkleLeft).ok_or(SpawnError::Body)?.anchor.y;
        for (ball, (foot, ankle)) in
            balls.iter_mut().zip([(Segment::FootLeft, Joint::AnkleLeft), (Segment::FootRight, Joint::AnkleRight)])
        {
            // The ball under the sole, ahead of the ankle, in the foot's own frame (its x forward, its y up).
            let pose = world.pose(self.body(foot).ok_or(SpawnError::Body)?).ok_or(SpawnError::Body)?;
            let at = pose.inverse().transform_point(self.ankle(world, ankle).ok_or(SpawnError::Body)?);
            *ball = at + DVec3::new(ahead, -lift, 0.0);
        }
        let height = self.anchor(world, Joint::HipLeft).map_or(0.0, |h| h.y);
        let base = ladder.rung(0).and_then(|b| world.pose(b)).ok_or(SpawnError::Body)?;
        let mount = (base.inverse().transform_point(ladder.bottom), base.rotation.inverse() * ladder.toward);
        let mut climb = Climbing {
            ladder,
            mount,
            law,
            conditions,
            holds: [None; 4],
            moving: None,
            balls,
            heel: DVec3::new(-ahead, lift, 0.0),
            height,
            waited: 0.0,
            arms: [[DQuat::IDENTITY; 3]; 2],
        };
        for limb in 0..4 {
            if let Some(k) = climb.law.holds.get(limb).copied().flatten() {
                let grasp = self.take_rung(world, &climb, limb, k)?;
                if let Some(h) = climb.holds.get_mut(limb) {
                    *h = Some(grasp);
                }
            }
        }
        Ok(climb)
    }

    /// Sets both arms in `posture` to reach, free, for the rungs the hands take at the foot of `ladder`, trying the
    /// hand's rotations in turn ([`hands`]): the approach before [`Self::grip_ladder`].
    pub fn reach_for_ladder(&mut self, world: &World, ladder: &Ladder, posture: &mut Posture) {
        let start = Climber::at_foot(ladder.pitch, u32::try_from(ladder.rungs.len()).unwrap_or(0));
        for limb in [0, 2] {
            let Some(k) = start.holds.get(limb).copied().flatten() else { continue };
            let point = ladder.hold_at(limb, k);
            for hand in hands(side_of(limb), ladder.toward) {
                if self
                    .free_reach_posture(world, side_of(limb), &Grip { point, hand }, Radians::new(0.3), posture)
                    .is_ok()
                {
                    break;
                }
            }
        }
    }

    /// The posture of a climb, and the climb moved on by a step of the world: the reduced climber stepped, rows let go
    /// and taken as its holds change, a moving limb on its path, the legs pushing the hips toward their place over the
    /// feet, the arms on their rungs. A rung's hold that the world refuses is left untaken. A person who is out lets go and falls
    /// ([`crate::blow`]).
    pub fn climbing_posture(&mut self, world: &mut World, climb: &mut Climbing) -> Posture {
        if self.is_out() {
            climb.let_go(world);
            return self.balance_posture(world, climb.ladder.toward);
        }
        self.read_blows(world);
        let dt = world.settings().step.value();
        climb.follow_ladder(world);
        // A limb at the end of its move lands only once it is at its rung (or has waited [`LATEST`]): the reduced
        // climber's move is its plan, the drives' pace the world's.
        let arriving = climb.law.moving.filter(|(_, left, _)| *left <= dt);
        let miss = arriving.and_then(|(limb, _, to)| {
            Some((self.limb_point(world, climb, limb)? - climb.ladder.hold_at(limb, to)).length())
        });
        let done = climb.moving.is_none_or(|m| m.elapsed >= m.total);
        let near = if climb.waited > LATEST { NEAR_ENOUGH } else { ARRIVED };
        let arrived = arriving.is_none() || (done && miss.is_none_or(|m| m < near));
        climb.waited = if arriving.is_some() { climb.waited + dt } else { 0.0 };
        if arrived {
            climb.law.step(Seconds::new(dt), &climb.conditions);
        } else if climb.waited > LATEST {
            // A limb that has not come to its rung by now starts its path again from where it is: it never takes a
            // rung it is far from.
            climb.waited = 0.0;
            if let Some(m) = climb.moving
                && let Some(from) = self.limb_point(world, climb, m.limb)
            {
                climb.moving = Some(Move { from, elapsed: 0.0, ..m });
            }
        }
        self.follow_holds(world, climb, dt);
        let mut posture = Posture::default();
        let points: [Option<DVec3>; 4] = core::array::from_fn(|limb| Self::limb_target(climb, limb));
        self.climbing_legs(world, climb, &points, &mut posture);
        self.climbing_arms(world, climb, &points, &mut posture);
        self.climbing_statics(world, climb, &mut posture);
        posture
    }

    /// Lets go and takes rows as the climber's holds change, and records a limb that starts to move.
    fn follow_holds(&self, world: &mut World, climb: &mut Climbing, dt: f64) {
        for limb in 0..4 {
            let law = climb.law.holds.get(limb).copied().flatten();
            let held = climb.holds.get(limb).copied().flatten();
            match (law, held) {
                (None, Some(grasp)) => {
                    grasp.release(world);
                    if let Some(h) = climb.holds.get_mut(limb) {
                        *h = None;
                    }
                }
                (Some(k), None) => {
                    let taken = self.take_rung(world, climb, limb, k).ok();
                    if let Some(h) = climb.holds.get_mut(limb) {
                        *h = taken;
                    }
                }
                _ => {}
            }
        }
        climb.moving = match climb.law.moving {
            Some((limb, left, _)) if climb.moving.is_none_or(|m| m.limb != limb) => {
                self.limb_point(world, climb, limb).map(|from| {
                    // As slow again as the law slows its move for a lone hand near its cap.
                    let least = if is_hand(limb) { HAND_PATH } else { FOOT_PATH };
                    let slower = det::max((left + dt) / MOVE, 1.0);
                    Move { limb, from, total: det::max(left + dt, least * slower), elapsed: 0.0 }
                })
            }
            Some(_) => climb.moving.map(|m| Move { elapsed: m.elapsed + dt, ..m }),
            None => None,
        };
    }

    /// Takes rung `k` with limb `limb`: three rows from its hand's grip point or its foot's ball to the rung.
    fn take_rung(&self, world: &mut World, climb: &Climbing, limb: usize, k: u32) -> Result<Grasp, SpawnError> {
        let rung = climb.ladder.rung(k).ok_or(SpawnError::Body)?;
        let at = climb.ladder.hold_at(limb, k);
        let caps = climb.caps(limb);
        if is_hand(limb) {
            return self.grasp(world, side_of(limb), rung, at, caps);
        }
        let foot = self.body(foot_of(limb)).ok_or(SpawnError::Body)?;
        let point = self.limb_point(world, climb, limb).ok_or(SpawnError::Body)?;
        held(world, (foot, point), (rung, at), caps)
    }

    /// Limb `limb`'s point that holds, world: a hand's grip point or a foot's ball.
    fn limb_point(&self, world: &World, climb: &Climbing, limb: usize) -> Option<DVec3> {
        if is_hand(limb) {
            return self.grip_point(world, side_of(limb));
        }
        let foot = foot_of(limb);
        let ball = climb.balls.get(usize::from(foot == Segment::FootRight)).copied()?;
        Some(world.pose(self.body(foot)?)?.transform_point(ball))
    }

    /// Where limb `limb`'s point is asked to be: on its rung while it holds, on its path while it moves.
    fn limb_target(climb: &Climbing, limb: usize) -> Option<DVec3> {
        if let Some(k) = climb.law.holds.get(limb).copied().flatten() {
            return Some(climb.ladder.hold_at(limb, k));
        }
        let (moving, _, to) = climb.law.moving?;
        let m = climb.moving.filter(|m| m.limb == limb && moving == limb)?;
        let s = det::clamp(m.elapsed / m.total, 0.0, 1.0);
        let end = climb.ladder.hold_at(limb, to);
        let bow = -climb.ladder.toward * (OUT * det::sin(core::f64::consts::PI * s));
        Some(m.from + (end - m.from) * minimum_jerk(s) + bow)
    }
}
