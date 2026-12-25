//! A walking step's swing: the free ankle along its planned path in time, the stance foot steering the capture point.

use kn_math::{DQuat, DVec3, det};
use kn_person_balance::lipm::Stance;
use kn_person_motion::gait::SwingPath;
use kn_physics::World;

use super::down::Way;
use super::lift::Next;
use super::{Walk, pitch, treads};
use crate::hold::Posture;
use crate::leg::Leg;
use crate::rig::Person;
use crate::step::{Gait, Phase, Swing, flat, minimum_jerk};

/// How far below the ground the ankle is aimed once the path has ended, so the foot meets it, m (as a capture
/// step's, §361).
const PRESS: f64 = 0.02;
/// How long the press takes to come in once the path has ended, s.
const PRESSING: f64 = 0.1;
/// The share of the swing before which a touch is a scuff, not a footfall.
const LANDS_FROM: f64 = 0.5;
/// The share of the swing after which the foot's placement across the heading is held (estimate, §416).
const HOLD_FROM: f64 = 0.5;
/// How far the aim leans out on a slope against the foot's miss across the heading from there on, over the miss, and the share of the swing over which
/// the lean comes in (searched, §1222: 2, 3, 4, 5, 7 and 10 times).
const LEANS: f64 = 7.0;
const LEANING: f64 = 0.2;
/// The share of the swing after which the foot's placement along the heading is held (estimate, §428).
const HOLD_ALONG: f64 = 0.75;
/// The longest a walking swing may last, over its planned time, before it is counted down.
const LONGEST: f64 = 3.0;
/// How far over a step up's level the foot is held from the toe's coming this near its nose until the heel is past
/// it, m (estimate, `docs/decisions.md` §468).
const NOSE_CLEAR: f64 = 0.04;
/// How far the held footfall goes on out in a turn at most, m (estimate, §1500).
const FARTHER: f64 = 0.1;
/// The share of the swing for which the foot's letting down waits at most for a foot that lags its path (tried, §1500: 0.05 to 0.5;
/// waiting longer, slow and crouched walks stand on one foot too long).
const WAITS: f64 = 0.12;
/// The least a step goes, m, for its foot to be let down by the way it has gone.
const GOES: f64 = 0.1;

impl Person {
    /// The posture of a walking swing, and the swing moved on by a step of the world: the free leg placed in the
    /// world on the ankle's planned path at its time (`kn-person-motion`'s swing path), the foot level; the stance
    /// foot as a capture step's, its centre of pressure from [`Self::walk_aim`]. It lands at the free foot's first
    /// touch past half its time.
    pub(crate) fn walk_swing(&mut self, world: &World, sw: &Swing, heading: DVec3) -> Posture {
        let (Some(path), Some(walk)) = (sw.plan, self.walk) else {
            return Posture::default();
        };
        let stance = Stance::of(&self.layout);
        let dt = world.settings().step.value();
        let (leg, other) = (Leg::of(sw.side), Leg::of(1 - sw.side));
        let Some(st) = self.ankle(world, other.ankle) else {
            return Posture::default();
        };
        let way = Way::of(&path);
        let slower = way.slower(pitch::pitch(st, path.to, heading));
        let time = det::max(path.time(walk.cadence.swing.value()) * slower, dt);
        let s = sw.t / time;
        let phase = if s < LANDS_FROM { Phase::Tuck } else { Phase::Lower };
        let sw = Swing { phase, ..*sw };
        let (target, cop) = self.aim(world, &sw, st, heading, &stance);
        let heading = walk.steered(heading);
        // The placement across is decided by the first part of the swing and then held, so the capture point's
        // extrapolation, steep late in a swing, does not swing the foot from side to side as it comes down.
        let across = DVec3::Y.cross(heading);
        let base = DVec3::new(st.x, 0.0, st.z);
        let target = held(&walk, &path, (target, st), (s, heading));
        // Never short of a step up's nose by its heel: the foot lands whole on the level it steps up to (§468).
        let target = match path.nose {
            Some((at, ..)) => {
                let way = (path.to - path.from).with_y(0.0).normalize_or(heading);
                let short = (at - target).dot(way) + self.sole_plan().heel.value();
                target + way * det::max(short, 0.0)
            }
            None => treads::onto(&path, target, &self.sole_plan(), heading),
        };
        if let Some(w) = self.walk.as_mut() {
            w.placed = Some(target);
        }
        let sw = Swing { aside: across * (target - base).dot(across), ..sw };
        let mut posture = self.swung(world, &sw, (target, cop), st, &stance, false);
        // The plan's footfall moved across to where the capture point places it, the move shared along the path.
        let shift = target - DVec3::new(path.to.x, 0.0, path.to.z);
        // On a slope the ground there is as much higher or lower.
        let shift = shift + DVec3::Y * (path.slope * shift.dot(heading));
        let ankle = if s < 1.0 {
            path.at(s) + shift * minimum_jerk(s)
        } else {
            path.to + shift - DVec3::Y * (PRESS * minimum_jerk((sw.t - time) / PRESSING))
        };
        let ankle = match self.ankle(world, leg.ankle) {
            Some(a) if s < 1.0 => ankle.with_y(det::max(ankle.y, let_down(&path, shift, s, a))),
            _ => ankle,
        };
        // Over a step up's nose the foot is held over the level it steps up to, wherever it lags its path (§468).
        let sole = self.sole_plan();
        let here = self.ankle(world, leg.ankle);
        let ankle = match here.and_then(|a| path.over_nose(a, &sole, NOSE_CLEAR)) {
            Some(least) => ankle.with_y(det::max(ankle.y, least)),
            None => ankle,
        };
        // The leg's swing twists the pelvis, and the knee, straightening out of its plane, carries the foot in across the heading, by up to
        // 0.1 m (§582). In a turn, where the body falls to the outside, and onto a tread the aim leans out by the miss once the placement is
        // held; on a slope, where the body falls over a foot that lands nearer than it was placed, by [`LEANS`] times it (§1222).
        let sloping = sw.slope != DVec3::ZERO && path.tread.is_none() && path.nose.is_none();
        let ankle = match here {
            Some(a) if s >= HOLD_FROM && (sloping || walk.turned || path.tread.is_some()) => {
                let leans = if sloping { LEANS * det::min((s - HOLD_FROM) / LEANING, 1.0) } else { 1.0 };
                ankle + across * ((ankle - a).dot(across) * leans)
            }
            _ => ankle,
        };
        // Onto a tread the toe comes down first ([`super::treads`]).
        let (turn, higher) = treads::toe_down(&path, s, &sole);
        let ankle = ankle + DVec3::Y * higher;
        if turn > 0.0 {
            let tipped = DQuat::from_axis_angle(across.normalize_or(DVec3::Z), turn) * sw.sole;
            if let (Some(o), Some(q)) =
                (posture.offsets.get_mut(leg.ankle.index()), self.foot_offset(world, leg, tipped))
            {
                *o = q;
            }
        }
        if let Some((hip, knee)) = self.bend_to(world, leg, ankle).and_then(|b| self.bend_offsets(world, leg, b)) {
            if let Some(o) = posture.offsets.get_mut(leg.hip.index()) {
                *o = hip;
            }
            if let Some(o) = posture.offsets.get_mut(leg.knee.index()) {
                *o = knee;
            }
        }
        // Up steep ground the stance knee lifts the hip over the line to the footfall and the pelvis leans
        // ([`super::lift`]).
        let gentle = posture.offsets.get(other.knee.index()).copied().unwrap_or_default();
        let to = path.to + DVec3::Y * treads::lands_higher(&path, &sole);
        let onward = Next { to, left: det::max(time - sw.t, 0.0), way };
        for (joint, offset) in [
            (other.hip, self.pelvis_lean(world, other.hip, (st, onward), heading)),
            (other.knee, self.stance_lift(world, 1 - sw.side, (onward, heading), gentle)),
        ] {
            if let (Some(o), Some(q)) = (posture.offsets.get_mut(joint.index()), offset) {
                *o = q;
            }
        }
        // A touch counts as the footfall only with the foot over the level it steps to: a toe on a step's nose is not
        // one (§468).
        let touching = self.stands_upon(world, leg.foot).is_some();
        let over = here.is_some_and(|a| path.past_nose(a, &sole));
        let aloft = sw.aloft || !touching;
        let touching = touching && over;
        let next = Swing { t: sw.t + dt, aloft, ..sw };
        if (aloft && phase == Phase::Lower && touching) || s > LONGEST {
            self.touch_down(world, &next);
        } else {
            self.gait = Gait::Swinging(next);
        }
        posture
    }
}

/// The height the ankle, now at `ankle`, is let down to `s` of its swing along `path`, its footfall moved by `shift`: that of the path
/// where the foot has in fact come to. Let down by the clock, a foot that lags its path is on the ground short of its place,
/// and the walk's steps come out short and slow (§1500).
fn let_down(path: &SwingPath, shift: DVec3, s: f64, ankle: DVec3) -> f64 {
    let way = flat(path.to + shift - path.from);
    if s <= LANDS_FROM || way.length() < GOES {
        return f64::NEG_INFINITY;
    }
    let place = |s: f64| path.at(s) + shift * minimum_jerk(s);
    let gone = flat(ankle - path.from).dot(way);
    let (mut least, mut most) = (det::max(LANDS_FROM, s - WAITS), s);
    for _ in 0..12 {
        let mid = 0.5 * (least + most);
        if flat(place(mid) - path.from).dot(way) < gone {
            least = mid;
        } else {
            most = mid;
        }
    }
    place(most).y
}

/// Where the foot is to land, `s` of the way through its swing along `path` over the stance foot at `st`: at `target`, by the capture
/// point, across the walk's `heading` or along it, as far as neither is held yet to where it was placed.
fn held(walk: &Walk, path: &SwingPath, (target, st): (DVec3, DVec3), (s, heading): (f64, DVec3)) -> DVec3 {
    let across = DVec3::Y.cross(heading);
    // Across, held from [`HOLD_FROM`]; along, from [`HOLD_ALONG`]. Down a slope the foot comes down later than planned, and one held
    // across since is stepped past by then: it goes on after the capture point, but for the first step from standing (§1220).
    let follows = path.slope < -super::lift::SLOPED && walk.footfalls > 0;
    let Some(placed) = walk.placed else { return target };
    if s < HOLD_FROM || follows && s < HOLD_ALONG {
        return target;
    }
    if follows {
        return placed + across * (target - placed).dot(across);
    }
    // Held in a turn, it still goes on out, never back in, as the body falls out past it (§1500).
    let out = across * (path.to - st).dot(across).signum();
    let farther = if walk.turned { det::clamp((target - placed).dot(out), 0.0, FARTHER) } else { 0.0 };
    let placed = placed + out * farther;
    if s >= HOLD_ALONG { placed } else { placed + heading * (target - placed).dot(heading) }
}
