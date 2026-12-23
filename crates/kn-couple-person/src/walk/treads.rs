//! Down a stair's treads, a kerb or a low step (`docs/decisions.md` §801).
//!
//! - **Why it fell.** A tread, 0.25 to 0.32 m, is half a step long: a walk that keeps its step comes to it at twice the
//!   speed its feet can follow. And each foot lands a riser lower than the one behind, whose straight knee then pushes the
//!   body off forward, past the front foot, before that foot has taken any weight.
//! - **The step.** The swing goes from the tread behind to the next but one ([`kn_person_motion::gait::swing::SwingPath`]
//!   knows where it begins and ends): out over the edge at the height of the level it leaves until its heel is past, then
//!   down, the toe first, onto the tread and nowhere past it. Its time is the stair's own, not the pace's: people take
//!   stairs down at about 0.5 m/s along them whatever they do on the level (Fujiyama & Tyler 2004, the figure from
//!   memory, to verify).
//! - **The body.** The capture point is held over the foot that stands, not carried ahead to the next one ([`HELD`]); the
//!   standing knee lets the hip down in time for the front foot ([`super::down`]); and with both feet down the rear knee
//!   keeps to the hip's height over the front leg instead of straightening. The rear foot lifts only once the capture
//!   point has come over the front one, both ways ([`Person::over_front`]): the pendulum's own time does not hold while the
//!   weight goes from one level to the next.
//!
//! The numbers were searched for in the engine over random stairs, kerbs and low steps.

use kn_math::{DQuat, DVec3, det};
use kn_person_motion::gait::{Cadence, Sole, SwingPath};
use kn_physics::World;
use kn_units::{Meters, MetersPerSecond, Seconds};

use super::down::Way;
use crate::leg::Leg;
use crate::rig::Person;
use crate::step::{flat, minimum_jerk};

/// The time of a step from one tread to the next, s, and the swing's share of it (§801).
const TIME: f64 = 0.52;
const SWINGS: f64 = 0.68;
/// The shortest tread a step's time is read from, m.
const SHORTEST: f64 = 0.2;
/// How much longer the swing takes for each time it goes over the tread's own two, and the most times (§801).
const FARTHER: f64 = 0.8;
const FARTHEST: f64 = 2.5;
/// How far ahead of the standing ankle the capture point is held, m (§801).
pub(super) const HELD: f64 = 0.319;
/// The nearest and the farthest apart the feet are put across the heading, m, and how much farther out than the level
/// walk's (§801).
pub(super) const WIDTHS: [f64; 2] = [0.123, 0.323];
pub(super) const WIDER: f64 = 0.0324;
/// How far ahead of the front ankle the capture point has come when the rear foot lifts, m, and how far short of it
/// across the heading it may still be (§801).
const AHEAD: f64 = -0.0695;
const ASIDE: f64 = 0.101;
/// The longest both feet stay down waiting for it, s (estimate, §801).
const WAITS: f64 = 1.5;
/// How far in from the tread's edge the heel and the toe land, m (§801).
const HEEL_IN: f64 = 0.0273;
const TOE_IN: f64 = 0.0395;
/// How far the toe points down as it lands, rad, and the shares of the swing between which it turns (§801).
const TOE_DOWN: f64 = 0.0551;
const TURNS: [f64; 2] = [0.35, 0.85];
/// Where along the toe's length the ball of the foot stands, from the ankle (estimate, §801).
const BALL: f64 = 0.75;
/// What the treads ask of the standing leg (§801, [`super::down`]).
pub(super) const TREADS: Way = Way {
    climbs: super::lift::STEPS,
    over: 0.429,
    reaches: 0.994,
    sinks: 1.37,
    leans: 0.534,
    eased: 0.843,
    slower: 0.0,
    held_back: 0.0,
    ahead: 0.0,
};
/// The front leg's length with both feet down, over its whole length, that the rear knee keeps to (estimate, §801).
const FRONT: f64 = 0.985;
/// How far from the leg's length as it is the rear knee is asked, m: shorter and longer (estimate, §801).
const GIVES: [f64; 2] = [0.05, 0.02];
/// The least the front foot stands under the rear one for it, m (estimate, §801).
const LEAST_GIVEN: f64 = 0.08;
/// The shortest the rear leg is asked, over its whole length (estimate, §801).
const FOLDED: f64 = 0.55;
/// The fastest pace asked with a step down near, m/s (§801, [`Person::before_a_step`]).
pub(super) const PACE: f64 = 0.5;

/// The step's times for a swing along `path` onto a tread; none for a swing that is not a step down.
pub(super) fn cadence(path: &SwingPath, longest: Meters) -> Option<Cadence> {
    let tread = path.tread?;
    let length = det::clamp((tread.ends - tread.begins).length(), SHORTEST, det::max(longest.value(), SHORTEST));
    let far = det::clamp(flat(path.to - path.from).length() / (2.0 * length), 1.0, FARTHEST);
    let swing = TIME * SWINGS * (1.0 + FARTHER * (far - 1.0));
    let double = TIME * (1.0 - SWINGS);
    let time = swing + double;
    Some(Cadence {
        speed: MetersPerSecond::new(length / time),
        length: Meters::new(length),
        time: Seconds::new(time),
        swing: Seconds::new(swing),
        double: Seconds::new(double),
    })
}

/// The footfall `target` (on the ground plane) of a swing along `path`, kept on the tread it steps down to: the heel in
/// from the edge behind, the toe in from the one ahead, the heel first where the tread is shorter than the sole.
pub(super) fn onto(path: &SwingPath, target: DVec3, sole: &Sole, heading: DVec3) -> DVec3 {
    let Some(tread) = path.tread else { return target };
    let way = flat(path.to - path.from).normalize_or(heading);
    let x = (target - tread.begins).dot(way);
    let least = sole.heel.value() + HEEL_IN;
    let most = det::max((tread.ends - tread.begins).dot(way) - sole.toe.value() - TOE_IN, least);
    target + way * (det::clamp(x, least, most) - x)
}

/// How far down the toe points at the share `s` of a swing along `path`, rad, and how much higher the ankle stands for
/// it; nothing on a step that is not down.
pub(super) fn toe_down(path: &SwingPath, s: f64, sole: &Sole) -> (f64, f64) {
    if path.tread.is_none() {
        return (0.0, 0.0);
    }
    let [from, to] = TURNS;
    let turn = TOE_DOWN * minimum_jerk((s - from) / (to - from));
    (turn, raised(turn, sole))
}

/// How much higher the ankle stands over the level when the ball of the foot lands first, m.
pub(super) fn lands_higher(path: &SwingPath, sole: &Sole) -> f64 {
    if path.tread.is_some() { raised(TOE_DOWN, sole) } else { 0.0 }
}

fn raised(turn: f64, sole: &Sole) -> f64 {
    BALL * sole.toe.value() * det::sin(turn)
}

impl Person {
    /// Whether the rear foot (`rear`) may lift for the swing `next`, `t` s into the double support: down a tread only with
    /// the capture point over the front foot, [`AHEAD`] of its ankle and [`ASIDE`] of it, or after [`WAITS`].
    pub(super) fn over_front(
        &self,
        world: &World,
        rear: usize,
        t: f64,
        xi: DVec3,
        (next, heading): (&SwingPath, DVec3),
    ) -> bool {
        if next.tread.is_none() || t > WAITS {
            return true;
        }
        let Some(front) = self.ankle(world, Leg::of(1 - rear).ankle) else { return true };
        let out = if rear == 0 { 1.0 } else { -1.0 };
        let off = xi - flat(front);
        off.dot(heading) > AHEAD && off.dot(DVec3::Y.cross(heading)) * out < ASIDE
    }

    /// The rear knee's offset with both feet down, the rear foot (`rear`) a tread above the front one: its leg as long as
    /// from its ankle to where the hip stands over the front leg, near straight; none after any other step.
    pub(super) fn rear_gives(&self, world: &World, rear: usize) -> Option<DQuat> {
        if !self.walk?.came_down {
            return None;
        }
        let (leg, front) = (Leg::of(rear), Leg::of(1 - rear));
        let (behind, ahead) = (self.ankle(world, leg.ankle)?, self.ankle(world, front.ankle)?);
        if behind.y - ahead.y < LEAST_GIVEN {
            return None;
        }
        let (hip, over) = (self.anchor(world, leg.hip)?, self.anchor(world, front.hip)?);
        let (l1, l2) = self.leg_lengths(leg)?;
        let full = l1 + l2;
        let straight = FRONT * full;
        let up = ahead.y + det::sqrt(det::max(straight * straight - flat(over - ahead).length_squared(), 0.0));
        let wanted = det::hypot(flat(hip - behind).length(), up - behind.y);
        let now = (hip - behind).length();
        let [shorter, longer] = GIVES;
        let reach = det::clamp(det::clamp(wanted, now - shorter, now + longer), FOLDED * full, full);
        self.knee_offset(leg, self.bend_for(leg, full - reach))
    }
}
