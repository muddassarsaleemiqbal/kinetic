//! A swing's posture: the stance foot carrying the weight, the free leg on its way to its target.

use kn_math::{DQuat, DVec3, det};
use kn_person_balance::lipm::{G, Stance, capture_step};
use kn_person_body::Joint;
use kn_physics::World;
use kn_units::Seconds;

use super::deep;
use super::gait::{Gait, Phase, Swing, flat};
use crate::hold::Posture;
use crate::leg::{Bend, Leg};
use crate::rig::Person;
use crate::statics::Support;

/// How high the raised foot's ankle is aimed over its height standing, over the stature: 9 cm at 1.755 m
/// (estimate, `docs/decisions.md` §361).
const CLEARANCE: f64 = 0.05;
/// The share of its clearance the raised foot must reach before the knee reaches out (estimate, §378).
const CLEAR: f64 = 0.5;
/// How far below its standing height the ankle is aimed as the foot comes down, so it meets the ground, m
/// (estimate, §361).
const PRESS: f64 = 0.02;
/// The knee's least bend while the hip swings, rad: 50° (estimate, §361).
const TUCK: f64 = 0.87;
/// How near its target a joint must come before the swing's next phase, rad (estimate, §361).
const NEAR: f64 = 0.1;
/// How near over its target, on the ground plane, the free ankle must come before it is lowered, m (estimate,
/// §361).
const OVER: f64 = 0.03;
/// How long the foot takes to come down from its clearance onto the ground, s: the place it is lowered from is its
/// ankle carried on this long at its speed (estimate, `docs/decisions.md` §366).
const LOWERING: f64 = 0.1;
/// How much farther apart than they stood a capture step sets the feet for it to be one to the side, m (estimate, §1221).
const SIDESTEP: f64 = 0.02;
/// How long the stance knee takes to come back straight from the dip a capture step's landing leaves it in, s
/// (estimate, `docs/decisions.md` §375).
const RISE: f64 = 0.4;
/// The centre of mass's rise over its support past which the stance knee's return to straight waits, m/s (estimate,
/// `docs/decisions.md` §428).
const RISING: f64 = 0.1;
/// The centre of mass's vertical speed under which the body counts as settled on the stance leg, m/s (estimate,
/// §375).
const SETTLED_RISE: f64 = 0.1;
/// How far toward the closing foot, over the stance sole's sideways reach, the capture point is held while it
/// closes up (estimate, §375).
const INWARD: f64 = 0.75;
/// The most the stance knee bends to bring the hip down for a capture step's foot to reach the ground, m of the
/// hip's height (estimate, §378).
const SINK: f64 = 0.12;
/// How fast the hip is brought down or let back up for it, m/s (estimate, §378).
const SINK_RATE: f64 = 0.5;
/// When the foot is lowered at the latest, over the planned swing (estimate, §361).
const LATE: f64 = 1.5;
/// The longest the free foot stays tucked, waiting to clear the ground, before the knee reaches out anyway, over the
/// planned swing (estimate, `docs/decisions.md` §403).
const TUCK_LONGEST: f64 = 1.25;
/// How far short of the capture point a step back lands, m: a straight leg's touchdown takes about this much of the
/// capture point's lead away, which the point-mass pendulum does not have (estimate, §361).
const SHORT: f64 = 0.10;
/// How far short of it a step ahead lands, m: less, since the stance heel now lifts at the end of the ankle's range
/// and the body rolls over the toes, carrying the capture point further than over a flat foot (estimate, §400).
const SHORT_AHEAD: f64 = 0.055;
/// How far out past it a step out of a landing lands across the heading, m: level with it, the body drifted on over the foot (tried, §1267).
const BEYOND: f64 = 0.05;
/// How long after touchdown the capture point is read for the landing, s: past the touchdown's collision (§361).
const SETTLE: f64 = 0.05;
/// How far the aim leans against the free foot's miss on the ground plane as it reaches and comes down, over the
/// miss (estimate, §361).
const LEAN: f64 = 1.5;
/// The longest a swing may last before it is counted down, over the planned swing.
const LONGEST_SWING: f64 = 3.0;
/// The least time the weight takes to shift onto the front foot after a capture step, s (estimate, §361).
const SHIFT_LEAST: f64 = 0.2;
/// How near the stance foot's quiet-stance point the capture point must come before the rear foot closes up, m
/// (estimate, §361).
const SHIFTED: f64 = 0.02;
/// The longest the weight may take to shift before the rear foot closes up anyway, s (estimate, §361).
const LONGEST_SHIFT: f64 = 1.0;
/// How far past the front ankle the capture point may be once a walk that stops has landed, m: farther, the foot can hardly turn it back, and the walk takes a step more (tried with
/// nothing and with 5, 12, 20 and 35 kg in the hands, §1198).
const CARRIED_ON: f64 = 0.115;
/// The cosine of the trunk's tilt past which, with a load in the hands, it does so too, 14°: the front hip alone cannot raise a back so far bowed under 35 kg, which went on down to the
/// ground (tried with 5, 20 and 35 kg, §1198).
const BOWED: f64 = 0.97;
/// The capture point's tracking gain about the stance foot's quiet-stance point while the other foot closes up
/// (§2.1).
const GAIN: f64 = 2.0;

impl Person {
    /// The posture of a swing, and the swing moved on by a step of the world: landed at the free foot's first
    /// contact once it is past its tuck; after a capture step, the rear foot lifts to close up once the weight is
    /// over the front foot.
    pub(crate) fn swing_posture(&mut self, world: &World, heading: DVec3) -> Posture {
        let Gait::Swinging(sw) = self.gait else {
            return Posture::default();
        };
        let stance = Stance::of(&self.layout);
        let dt = world.settings().step.value();
        // The foot's place at lift-off rides with the support, so a rear foot left where it stood stays there on a
        // moving deck.
        let rides = self.support.velocity * dt;
        let sw = Swing { from: sw.from + rides, stands: sw.stands + rides, ..sw };
        if sw.plan.is_some() && sw.phase != Phase::Shift {
            return self.walk_swing(world, &sw, heading);
        }
        if sw.phase == Phase::Shift
            && let Some(posture) = self.walk_double(world, &sw, heading)
            && self.walk_on(world, &sw, heading)
        {
            return posture;
        }
        let (leg, other) = (Leg::of(sw.side), Leg::of(1 - sw.side));
        let Some(st) = self.ankle(world, other.ankle) else {
            return Posture::default();
        };
        let (target, cop) = self.aim(world, &sw, st, heading, &stance);
        // A step back's foot carried back past its target is lowered where it will come down
        // rather than pulled back: landing beyond the capture point leaves it between the feet. A step ahead keeps
        // §361's aim, which the push sweeps hold to (§378).
        let ahead = self
            .ankle(world, leg.ankle)
            .zip(self.ankle_velocity(world, leg.ankle))
            .map(|(a, v)| flat(a + (v - self.support.velocity) * LOWERING));
        let back = (target - flat(st)).dot(heading) < 0.0;
        let past =
            back && sw.capture && sw.phase != Phase::Tuck && ahead.is_some_and(|p| (p - target).dot(heading) < 0.0);
        let here = self.ankle(world, leg.ankle).map(flat);
        let target = match here {
            Some(p) if past && sw.phase == Phase::Lower => p,
            _ => target,
        };
        let posture = self.swung(world, &sw, (target, cop), st, &stance, back);
        let touching = self.ground_under(world, leg.foot).is_some();
        let aloft = sw.aloft || !touching;
        if sw.phase == Phase::Shift && self.walk_on(world, &sw, heading) {
            return posture;
        }
        if sw.phase == Phase::Shift {
            let (xi, _) = self.whole_capture(world, sw.ground);
            let past = (xi - flat(st)).dot(heading);
            if sw.t < SETTLE
                && sw.t + dt >= SETTLE
                && let Some(landing) = self.landing.as_mut()
            {
                landing.capture = xi;
            }
            let bowed = self.carried_mass() > 0.0 && (self.trunk(world) * DVec3::Y).y < BOWED;
            if (SETTLE..SHIFT_LEAST).contains(&sw.t) && (past > CARRIED_ON || bowed) {
                self.walk_more();
            }
            let along = past - stance.lead.value();
            // The stance leg back up from the landing's dip and the body no longer rising or sinking, so the rear foot
            // never lifts while the body is carried up off the stance foot (§375).
            let risen = self.rise.is_none_or(|r| r.t >= RISE) && self.centre_of_mass(world).1.y.abs() < SETTLED_RISE;
            if (sw.t >= SHIFT_LEAST && along.abs() < SHIFTED && risen) || sw.t > LONGEST_SHIFT {
                self.lift(world, sw.side, heading, Some((self.wide_to_crouch(sw.aside), sw.sole)));
            } else {
                self.gait = Gait::Swinging(Swing { t: sw.t + dt, ..sw });
            }
            return posture;
        }
        let swing = stance.swing.value();
        let now = self.ankle(world, leg.ankle).and_then(|a| self.bend_to(world, leg, a));
        let high = self.over(world, leg, target, sw.under(target), 0.0);
        let near = |f: fn(&Bend) -> f64| matches!((now, high), (Some(a), Some(b)) if (f(&a) - f(&b)).abs() < NEAR);
        // Over the target where the foot would come down: its ankle carried on by its own speed over the support for
        // the time lowering takes, so a foot sweeping past at a hip's full swing is not lowered on the way through.
        let over = self
            .ankle(world, leg.ankle)
            .zip(self.ankle_velocity(world, leg.ankle))
            .is_some_and(|(a, v)| (flat(a + (v - self.support.velocity) * LOWERING) - target).length() < OVER);
        // Clear of the ground before the knee reaches out: a foot that starts ahead of its target (closing up behind
        // a step back) has its hip near its aim at once, and reached out at once it scuffs the ground (§378).
        let lift = self.layout.joint(Joint::AnkleLeft).map_or(0.0, |p| p.anchor.y);
        let clear = self
            .ankle(world, leg.ankle)
            .is_some_and(|a| a.y - lift - sw.under(flat(a)) >= CLEAR * CLEARANCE * self.layout.build.stature().value());
        // A deep step's foot comes down as soon as it nears its place ([`super::deep`]).
        let nears = sw.deep.is_some() && here.is_some_and(|p| (target - p).dot(heading) < deep::NEAR);
        let phase = match sw.phase {
            // The planned swing over, the knee reaches out only once the foot is clear, or at the latest at
            // [`TUCK_LONGEST`]: reached out at once, a foot skimming the ground under a body thrown forward hard
            // touched down short, at 5 m/s, and slid past its target (§403).
            Phase::Tuck if (near(|b| b.hip) || sw.t >= swing) && (clear || sw.t >= TUCK_LONGEST * swing) => {
                Phase::Reach
            }
            Phase::Reach if (near(|b| b.knee) && over) || nears || past || sw.t >= LATE * swing => Phase::Lower,
            p => p,
        };
        let lowering = if sw.phase == Phase::Lower { sw.lowering + dt } else { 0.0 };
        let next = Swing { t: sw.t + dt, phase, lowering, aloft, ..sw };
        if (aloft && sw.phase != Phase::Tuck && touching) || sw.t > LONGEST_SWING * swing {
            self.touch_down(world, &next);
        } else {
            self.gait = Gait::Swinging(next);
        }
        posture
    }

    /// The ankle `joint`'s velocity, world: its shank's at the ankle's centre.
    fn ankle_velocity(&self, world: &World, joint: Joint) -> Option<DVec3> {
        let at = self.ankle(world, joint)?;
        let shank = self.body(joint.parent())?;
        let centre = world.pose(shank)?.position;
        let (v, w) = world.velocity(shank)?;
        Some(v + w.cross(at - centre))
    }

    /// Where the free foot goes and where the stance foot's centre of pressure stands, on the ground plane. A capture
    /// step lands [`SHORT`] of the capture point carried to touchdown about the stance foot's edge; the closing step
    /// lands beside the stance foot, and while the weight shifts the rear foot stays where it is, the stance foot's
    /// centre of pressure holding the capture point to its quiet-stance point.
    pub(crate) fn aim(&self, world: &World, sw: &Swing, st: DVec3, heading: DVec3, stance: &Stance) -> (DVec3, DVec3) {
        if let Some(aimed) = self.walk_aim(world, sw, st, heading, stance) {
            return aimed;
        }
        let (xi, w) = self.whole_capture(world, sw.ground);
        let base = flat(st);
        // Across the heading, the stance foot's centre of pressure holds the capture point over its ankle within the
        // sole's reach to the side (§2.1's law across the foot).
        let across = DVec3::Y.cross(heading);
        let lateral = (xi - base).dot(across);
        let side = crate::stand::SIDE_REACH * stance.sole_width.value();
        // While the rear foot closes up, the capture point is brought toward the side it will land on, to the
        // sole's inner edge but no further, so less of the weight has to cross once both feet stand (§375).
        let inward = if sw.capture { 0.0 } else { INWARD * side * sw.aside.normalize_or(DVec3::ZERO).dot(across) };
        let aside = across * det::clamp(lateral + GAIN * (lateral - inward), -side, side);
        if sw.capture && sw.phase != Phase::Shift {
            let toe = edge(stance, st, xi, heading);
            let remaining = Seconds::new(det::max(stance.swing.value() - sw.t, 0.0));
            let end = capture_step(xi, toe, w, remaining, DVec3::ZERO);
            let longest = stance.longest_step.value();
            let along = (end - base).dot(heading);
            // Short of it, but never past the stance foot the other way (§400).
            let ahead = sw.deep.map_or(SHORT_AHEAD, deep::short);
            let short = if along >= 0.0 { det::max(along - ahead, 0.0) } else { det::min(along + SHORT, 0.0) };
            let reach = det::clamp(short, -longest, longest);
            // Across the heading, the capture point too, but never nearer the stance foot than the feet stood.
            let width = sw.aside.length();
            let out = sw.aside.normalize_or(DVec3::ZERO);
            let beyond = if self.stumbles { BEYOND } else { 0.0 };
            let wide = det::clamp((end - base).dot(out) + beyond, width, det::max(width, longest));
            // A step to the side goes where the body will be once the foot is down, the time it takes to come down
            // counted, and a foot already farther out comes down there and is not brought back in (§1221).
            let wide = if wide > width + SIDESTEP {
                let left = if sw.phase == Phase::Lower { det::max(LOWERING - sw.lowering, 0.0) } else { LOWERING };
                let time = Seconds::new(det::max(remaining.value(), left));
                let end = capture_step(xi, toe + aside, w, time, DVec3::ZERO);
                let there = det::clamp((end - base).dot(out) + beyond, width, longest);
                let foot = self.ankle(world, Leg::of(sw.side).ankle).map_or(0.0, |a| (flat(a) - base).dot(out));
                if sw.phase == Phase::Tuck { there } else { det::max(there, det::min(foot, longest)) }
            } else {
                wide
            };
            return (base + heading * reach + out * wide, toe + aside);
        }
        // The weight shifting onto the stance foot, or the other foot closing up beside it: its centre of pressure
        // holds the capture point to its quiet-stance point.
        let lead = stance.lead.value();
        let along = (xi - base).dot(heading);
        let p = det::clamp(along + GAIN * (along - lead), -stance.foot.behind.value(), stance.foot.ahead.value());
        // The closing foot lands beside the stance foot, but no nearer it across the heading than the capture point,
        // so a body already falling toward it is caught rather than carried past it (§378).
        let out = sw.aside.normalize_or(DVec3::ZERO);
        let wide = det::clamp((xi - base).dot(out), sw.aside.length(), stance.longest_step.value());
        let target = if sw.phase == Phase::Shift { flat(sw.from) } else { base + out * wide };
        (target, base + heading * p + aside)
    }

    /// The free leg's bend over `target`, its ankle `down` of the way (0 to 1) from raised to pressed into the ground.
    fn over(&self, world: &World, leg: Leg, target: DVec3, ground: f64, down: f64) -> Option<Bend> {
        let h = self.layout.build.stature().value();
        let level = ground + self.layout.joint(Joint::AnkleLeft).map_or(0.0, |p| p.anchor.y);
        let raised = CLEARANCE * h;
        self.bend_to(world, leg, target + DVec3::Y * (level + raised - (raised + PRESS) * down))
    }

    /// The posture: the free leg's hip and knee by the swing's phase, its foot level; the stance hip holding the
    /// pelvis upright; the stance foot carrying the weight through `cop`.
    pub(crate) fn swung(
        &mut self,
        world: &World,
        sw: &Swing,
        (target, cop): (DVec3, DVec3),
        st: DVec3,
        stance: &Stance,
        back: bool,
    ) -> Posture {
        let (leg, other) = (Leg::of(sw.side), Leg::of(1 - sw.side));
        let mut posture = Posture { free: [sw.side == 0, sw.side == 1], ..Posture::default() };
        // The leg's twist under a fast swing carries the foot sideways off the plane the hip aims it in, and its
        // swing carries it past; the aim leans the other way by the miss, so the foot itself comes over its target.
        // A closing step's foot still short of its target along its way is not aimed past it: leaning the aim ahead
        // of a foot already swinging fast toward the target carried it past the stance foot, and the body left
        // behind the closed feet fell back (§400).
        let aim = match (sw.phase, self.ankle(world, leg.ankle)) {
            (Phase::Reach | Phase::Lower, Some(a)) => {
                let miss = target - flat(a);
                let way = (target - flat(sw.from)).normalize_or(DVec3::ZERO);
                let ahead = if sw.capture { 0.0 } else { det::max(miss.dot(way), 0.0) };
                target + (miss - way * ahead) * LEAN
            }
            _ => target,
        };
        // Tucked while the hip swings, the knee bent at least [`TUCK`] so the foot clears the ground under a hip
        // slower than the knee; then the knee reaches out over the target, and the foot is lowered onto it along a
        // minimum-jerk path over [`LOWERING`] (Flash & Hogan 1985), not dropped at once.
        let bend = match sw.phase {
            Phase::Tuck => {
                self.over(world, leg, aim, sw.under(aim), 0.0).map(|b| Bend { knee: det::max(b.knee, TUCK), ..b })
            }
            Phase::Reach => self.over(world, leg, aim, sw.under(aim), 0.0),
            Phase::Lower => {
                let time = if sw.deep.is_some() { deep::LOWERING } else { LOWERING };
                self.over(world, leg, aim, sw.under(aim), minimum_jerk(sw.lowering / time))
            }
            // Resting on the ground, not pressed into it: pressed, the foot that closes up carries the weight, and
            // ahead of the stance foot after a step back it holds the body falling back over the heel (§378).
            Phase::Shift => {
                let raised = CLEARANCE * self.layout.build.stature().value();
                self.over(world, leg, aim, sw.under(aim), raised / (raised + PRESS))
            }
        };
        let mut set = |j: Joint, q: Option<DQuat>| {
            if let (Some(o), Some(q)) = (posture.offsets.get_mut(j.index()), q) {
                *o = q;
            }
        };
        if let Some((hip, knee)) = bend.and_then(|b| self.bend_offsets(world, leg, b)) {
            set(leg.hip, Some(hip));
            set(leg.knee, Some(knee));
        }
        // Behind the stance foot while the weight shifts, the foot turns with its shank and stands on its toes.
        if sw.phase != Phase::Shift {
            set(leg.ankle, self.foot_offset(world, leg, sw.sole));
        }
        let riding = sw.deep.and_then(|kind| self.pelvis_riding(world, other.hip, kind));
        set(other.hip, riding.or_else(|| self.pelvis_upright(world, other.hip)));
        set(other.knee, self.knee_return(world, 1 - sw.side));
        // A capture step whose target lies beyond the free leg's reach from the hip where it stands: the stance knee
        // bends to bring the hip down until it reaches, as far as [`SINK`]; only for a step back, which a straight
        // stance leg may leave the free foot short of the ground behind it (§378).
        let want = if back && sw.capture && matches!(sw.phase, Phase::Reach | Phase::Lower) {
            let level = sw.under(target) + self.layout.joint(Joint::AnkleLeft).map_or(0.0, |p| p.anchor.y) - PRESS;
            let short = self.anchor(world, leg.hip).map_or(0.0, |h| self.shortfall(leg, h, target + DVec3::Y * level));
            det::min(short + self.sink, SINK)
        } else {
            0.0
        };
        let most = SINK_RATE * world.settings().step.value();
        self.sink = if sw.capture { det::clamp(want, self.sink - most, self.sink + most) } else { 0.0 };
        if self.sink > 0.0 {
            set(other.knee, self.knee_offset(other, self.bend_for(other, self.sink)));
        }
        let weight = (stance.mass.value() + self.carried_mass()) * G;
        let at = cop + DVec3::Y * st.y;
        let asked = (at - st).cross(DVec3::Y * weight);
        let k = 1.0 - det::exp(-core::f64::consts::TAU * crate::stand::SMOOTHING * world.settings().step.value());
        if let Some(last) = self.ankle_torques.get_mut(1 - sw.side) {
            let last = last.get_or_insert(asked);
            *last += (asked - *last) * k;
            if let Some(slot) = posture.ankle_torques.get_mut(1 - sw.side) {
                *slot = Some(*last);
            }
        }
        if let Some(slot) = posture.soles.get_mut(1 - sw.side) {
            *slot = self.sole_support(world, other.foot, stance, 1.0);
        }
        if let Some(slot) = posture.feet.get_mut(1 - sw.side) {
            *slot = Some(Support::up(at, weight));
        }
        posture
    }

    /// The stance knee's offset on its way back to straight after a capture step's landing (`Rise`), straight once
    /// [`RISE`] has passed, and the return moved on by a step (in a walk, not while the body rises faster than
    /// [`RISING`]); none for the other leg or with no landing.
    pub(crate) fn knee_return(&mut self, world: &World, side: usize) -> Option<DQuat> {
        let rise = self.rise.filter(|r| r.side == side)?;
        // In a walk the return waits while the body still rises faster than [`RISING`], so a knee landed deep is not
        // straightened under a body already on its way up, launching it off the foot.
        let rising = self.centre_of_mass(world).1.y - self.support.velocity.y;
        let dt = if self.walk.is_some() && rising > RISING { 0.0 } else { world.settings().step.value() };
        self.rise = Some(super::Rise { t: rise.t + dt, ..rise });
        let left = 1.0 - minimum_jerk(rise.t / RISE);
        let axis = self.axes.get(Leg::of(side).knee.index())?.first().copied()?;
        Some(DQuat::from_axis_angle(axis, rise.from * left))
    }

    /// The offset for the hip `joint` that holds the pelvis upright in the world, its thigh as it stands: the target
    /// `R_pelvis · offset · rest` is the thigh's rotation when the pelvis stands upright, so the drive's error is the
    /// pelvis's tilt from upright, and its torque turns the pelvis back over a leg the ground holds (§2.3's trunk
    /// held to the upright).
    pub(crate) fn pelvis_upright(&self, world: &World, joint: Joint) -> Option<DQuat> {
        let thigh = world.pose(self.body(joint.child())?)?.rotation;
        let rest = *self.rest.get(joint.index())?;
        Some(self.upright.inverse() * thigh * rest.inverse())
    }
}

/// The stance foot's centre of pressure during a capture step: its toe for a step ahead, its heel for one back, on
/// the ground plane.
pub(crate) fn edge(stance: &Stance, ankle: DVec3, xi: DVec3, heading: DVec3) -> DVec3 {
    let reach = if (xi - flat(ankle)).dot(heading) >= 0.0 { stance.foot.ahead } else { -stance.foot.behind };
    flat(ankle) + heading * reach.value()
}

/// The minimum-jerk path's share at `x` of its time (clamped to 0 to 1), `x³ (10 − 15 x + 6 x²)` (Flash & Hogan,
/// *J. Neurosci.* 5, 1985).
pub(crate) fn minimum_jerk(x: f64) -> f64 {
    let x = det::clamp(x, 0.0, 1.0);
    x * x * x * (10.0 - 15.0 * x + 6.0 * x * x)
}
