//! Scrambling up a slope too steep to walk, on hands and feet (`person-body-balance.md` §2.4; `docs/decisions.md` §1218).
//!
//! Whoever cannot walk up any more bends down to the slope, sets both hands on it ahead of them and goes on with one hand or foot at a time: a foot, the hand on its side,
//! the other foot, the other hand. Three hold while one moves, and the body goes on at an even pace between them, leaning over each foot that stands alone.
//!
//! - **What holds them** is contact alone, boots by their toes and palms on the slope, each with its own friction. A plane steeper than that holds nobody, on two limbs or on
//!   four; hands bring balance, not grip, and that is what a walk runs out of first.
//! - **One place.** Hips and trunk have one place over the holds, and every limb is solved from it, as on a ladder ([`crate::climb`]).
//! - **Over the top** they crawl on until the edge is a step behind, lie down and get up as after a fall ([`Person::gets_up_again`]).
//! - **The weight** is shared straight up between the limbs that hold, by the least pushes whose moments about the centre of mass come to nothing.

use kn_math::{DMat3, DQuat, DVec3, det};
use kn_person_balance::lipm::G;
use kn_person_body::skeleton::Side;
use kn_person_body::{Joint, Segment};
use kn_person_interact::reach::{Grip, Torso, reach};
use kn_person_motion::gait::plan::Ground;
use kn_person_motion::limb::Limb;
use kn_physics::World;
use kn_units::Radians;

use crate::hold::Posture;
use crate::leg::Leg;
use crate::rig::Person;
use crate::statics::Support;
use crate::step::minimum_jerk;

/// How far ahead of the feet the hands go, level, and how far out from the middle hands and feet are, m (estimates).
const AHEAD: f64 = 0.78;
const HANDS_OUT: f64 = 0.24;
const FEET_OUT: f64 = 0.13;
/// The hips over the feet, m over the leg's length, and ahead of them, m; the pelvis's lean forward and the trunk's further one, rad (estimates).
const HIPS: f64 = 0.80;
const HIPS_AHEAD: f64 = 0.02;
const PELVIS: f64 = 0.70;
const TRUNK: f64 = 0.45;
/// How much higher the hands are than the feet where the leans are as those say, m, and how much more the pelvis leans for each metre less, rad (the trunk half as much; estimates).
const RISES: f64 = 0.36;
const FLATTER: f64 = 1.1;
/// And how much lower the hips are then, over the leg's length for each metre (estimate).
const LOWER: f64 = 0.1;
/// How far behind their toes the edge is where they get up, m: a step back and some (estimate).
const CLEAR: f64 = 0.6;
/// How far the weight is to one side of the feet once they have tipped over, m (estimate: well outside of the hands).
const TIPPED: f64 = 0.40;
/// How low the weight hangs over the middle of the four holds once they lie on them, of their stature: on hands and feet it is at 0.26 to
/// 0.31, down on their belly over an edge at 0.11 to 0.17.
const LIES: f64 = 0.20;
/// How steep the ground may still be where they get up, rise over run (estimate).
const LEVEL: f64 = 0.05;
/// How far back the hips go on the way down, m, so that the weight stays over the feet until the hands are there (estimate).
const BACKS: f64 = 0.10;
/// Where over the soles the weight is kept meanwhile, m ahead of the ankles, how far the hips go for each metre that it is off, and at most, m (estimates).
const OVER_SOLES: f64 = 0.10;
const BALANCES: f64 = 1.5;
const BALANCES_MOST: f64 = 0.35;
/// How far the hips are moved against the body's sway to the side, m for each m/s, and at most, m (estimates: at 0.15 the sway grows as the
/// ground flattens; over an edge 14 of 24 tipped at 0.3, 3 at 0.4 and none at 0.5, §1501).
const DAMPS: f64 = 0.50;
const DAMPS_MOST: f64 = 0.15;
/// How long bending down to it takes, s; a cycle of all four limbs, s, and the share of it that each moves (estimates).
const BENDS: f64 = 1.4;
const CYCLE: f64 = 2.0;
const MOVES: f64 = 0.2;
/// How fast they go on, m/s level (an estimate: a slow scramble).
const PACE: f64 = 0.15;
/// The share of its time after which a moving limb is over its next hold: the drives come after (estimate).
const ARRIVES: f64 = 0.7;
/// How far the body may be ahead of its feet, m, before it goes on slower, and how much more stops it (estimates).
const AHEAD_OF_FEET: f64 = 0.08;
const STOPS: f64 = 0.10;
/// How fast they go up at most, m/s (an estimate: at 0.08 they tip over sideways after 15 s on 25° to 30°).
const CLIMBS: f64 = 0.05;
/// How high a hand or foot is lifted over the slope on its way, m, and how far the body leans over the foot that stays (estimates).
const LIFTED: f64 = 0.12;
const LEANS: f64 = 0.09;
/// How much of a cycle the lean goes ahead of the feet, for the body follows it (estimate).
const LEADS: f64 = 0.05;
/// How much further the body is asked to go than it still has to, over that, and at most, m (estimates): the drives give under the load that they are not told of.
const CORRECTS: f64 = 0.6;
const CORRECTS_MOST: f64 = 0.08;
/// The palm's grip point over what it lies on, m (estimate: half a palm).
const PALM: f64 = 0.03;
/// How far over its hold a limb is seen to hang, m (estimate).
const HANGS: f64 = 0.03;
/// How far a foot tips up toward the slope, rad: what is left of the ankle's range under a shank that leans forward (estimate).
const TIPS: f64 = 0.15;
/// When in the cycle each limb starts to move, over it: left hand, right hand, left foot, right foot.
const STARTS: [f64; 4] = [0.25, 0.75, 0.0, 0.5];

/// A scramble under way.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Scramble {
    /// Where the feet's middle was at the start, world, and the way up, level and unit.
    from: DVec3,
    way: DVec3,
    /// How far on the body is, m level, and how far bent down to it, 0 to 1.
    pub gone: f64,
    /// See `gone`.
    pub down: f64,
    /// Whether they go on: as set by whoever drives them. A moving limb comes down first.
    pub goes: bool,
    /// How fast, m/s level.
    pace: f64,
    /// How far into its cycle, 0 to 1.
    phase: f64,
    /// Where each limb holds, or came from while it moves: left hand, right hand, left foot, right foot, world.
    pub holds: [DVec3; 4],
    /// How far on its way each moving one is, 0 to 1.
    pub moves: [Option<f64>; 4],
}

/// Limb `k`'s way out to the right of the middle, m.
const fn out(k: usize) -> f64 {
    let far = if k < 2 { HANDS_OUT } else { FEET_OUT };
    if k.is_multiple_of(2) { -far } else { far }
}

impl Scramble {
    /// How far down they are, eased in and out.
    fn bent(&self) -> f64 {
        minimum_jerk(self.down)
    }

    /// To the right of the way up.
    fn right(&self) -> DVec3 {
        self.way.cross(DVec3::Y)
    }

    /// The point of `ground` that limb `k` takes with the body `gone` m on.
    fn place(&self, ground: &impl Ground, k: usize, gone: f64) -> DVec3 {
        let ahead = gone + if k < 2 { AHEAD } else { 0.0 };
        on_ground(ground, self.from + self.way * ahead + self.right() * out(k))
    }

    /// Where limb `k` is asked to be: at its hold, or on its way to the next.
    pub(crate) fn target(&self, ground: &impl Ground, k: usize) -> Option<DVec3> {
        let held = *self.holds.get(k)?;
        let Some(share) = self.moves.get(k).copied().flatten() else { return Some(held) };
        // It lands half its stay ahead of its place, for the body goes on over it meanwhile.
        let left = (1.0 - share) * MOVES + 0.5 * (1.0 - MOVES);
        let to = self.place(ground, k, self.gone + self.pace * CYCLE * left);
        let up = normal(ground, to, self.way) * (LIFTED * det::sin(core::f64::consts::PI * share));
        // Over what lies between, an edge for one.
        let mut at = held + (to - held) * minimum_jerk(det::min(share / ARRIVES, 1.0));
        at.y = det::max(at.y, on_ground(ground, at).y);
        Some(at + up)
    }

    /// Goes on by `dt` s.
    fn go_on(&mut self, ground: &impl Ground, dt: f64) {
        let on = |k: usize| self.holds.get(k).map_or(0.0, |h| (*h - self.from).dot(self.way));
        let feet = 0.5 * (on(2) + on(3));
        if self.down < 1.0 {
            self.down = det::min(self.down + dt / BENDS, 1.0);
            return;
        }
        if !self.goes && self.moves.iter().all(Option::is_none) {
            return;
        }
        let here = self.from + self.way * self.gone;
        let rise = (on_ground(ground, here + self.way * AHEAD).y - on_ground(ground, here).y) / AHEAD;
        // Over an edge they go as slowly as up to it until they are clear of it.
        let behind = (on_ground(ground, here).y - on_ground(ground, here - self.way * CLEAR).y) / CLEAR;
        let rise = det::max(rise, behind);
        self.pace = det::min(PACE, CLIMBS / det::max(rise, 1e-3));
        // It waits for feet that came down short.
        let before = self.gone - feet;
        self.gone += self.pace * dt * det::clamp(1.0 - (before - AHEAD_OF_FEET) / STOPS, 0.0, 1.0);
        self.phase = (self.phase + dt / CYCLE).rem_euclid(1.0);
        for (k, start) in STARTS.into_iter().enumerate() {
            let since = (self.phase - start).rem_euclid(1.0);
            let was = self.moves.get(k).copied().flatten();
            let share = (since < MOVES && (self.goes || was.is_some())).then_some(since / MOVES);
            if was.is_some() && share.is_none() {
                let to = self.place(ground, k, self.gone + self.pace * CYCLE * 0.5 * (1.0 - MOVES));
                if let Some(h) = self.holds.get_mut(k) {
                    *h = to;
                }
            }
            if let Some(m) = self.moves.get_mut(k) {
                *m = share;
            }
        }
    }
}

/// The point of `ground` over or under `p`.
fn on_ground(ground: &impl Ground, p: DVec3) -> DVec3 {
    DVec3::new(p.x, ground.height(p.x, p.z), p.z)
}

/// The way off `ground` at `p`, as steep as it is along `way`.
fn normal(ground: &impl Ground, p: DVec3, way: DVec3) -> DVec3 {
    let along = on_ground(ground, p + way * 0.05) - on_ground(ground, p - way * 0.05);
    way.cross(DVec3::Y).cross(along).normalize_or(DVec3::Y)
}

/// Where the body is to be: the hips' middle, world, and the pelvis's and the trunk's lean forward.
struct Place {
    hips: DVec3,
    pelvis: DQuat,
    trunk: DQuat,
}

impl Person {
    /// Starts to scramble up `way` (level, unit), which they face: the feet where they stand, the hands to go to `ground` ahead.
    #[must_use]
    pub fn scramble(&self, world: &World, way: DVec3, ground: &impl Ground) -> Option<Scramble> {
        let mid = self.ankles(world)?;
        let mut s = Scramble {
            from: mid + way * self.toe(),
            way,
            gone: 0.0,
            pace: 0.0,
            goes: true,
            down: 0.0,
            phase: 0.0,
            holds: [mid; 4],
            moves: [None; 4],
        };
        s.holds = core::array::from_fn(|k| s.place(ground, k, 0.0));
        for (k, ankle) in [(2, Joint::AnkleLeft), (3, Joint::AnkleRight)] {
            if let (Some(h), Some(a)) = (s.holds.get_mut(k), self.ankle(world, ankle)) {
                *h = on_ground(ground, a + way * self.toe());
            }
        }
        Some(s)
    }

    /// How far ahead of the ankles the weight is going to be, m: the centre of mass and its speed over the rate it would fall at.
    fn falls_ahead(&self, world: &World, way: DVec3) -> f64 {
        let (com, v) = self.centre_of_mass(world);
        let off = self.ankles(world).map_or(DVec3::ZERO, |a| com - a);
        off.dot(way) + v.dot(way) * det::sqrt(det::max(off.y, 0.1) / G)
    }

    /// Whether the scramble has come over the top: what is behind the feet and what is under the hands is as good as level, and nothing is on its way.
    #[must_use]
    pub fn is_over(&self, s: &Scramble, ground: &impl Ground) -> bool {
        let at = |k: usize| s.holds.get(k).map_or(DVec3::ZERO, |h| *h);
        let (hands, feet) = ((at(0) + at(1)) * 0.5, (at(2) + at(3)) * 0.5);
        let back = on_ground(ground, feet - s.way * CLEAR);
        s.down >= 1.0
            && (hands.y - back.y).abs() < LEVEL * (hands - feet).length()
            && s.moves.iter().all(Option::is_none)
    }

    /// Whether they have tipped over to a side, or come down on their belly, off their hands and feet: it does not go on from there, only
    /// by [`Person::gets_up_again`].
    #[must_use]
    pub fn has_tipped(&self, world: &World, s: &Scramble) -> bool {
        let (com, _) = self.centre_of_mass(world);
        let holds = 0.25 * s.holds.iter().map(|h| h.y).sum::<f64>();
        let lies = com.y - holds < LIES * self.layout.build.stature().value();
        s.down >= 1.0 && (lies || self.ankles(world).is_some_and(|a| (com - a).dot(s.right()).abs() > TIPPED))
    }

    /// The toes ahead of the ankle, m.
    fn toe(&self) -> f64 {
        self.layout.sole().0.value() - self.layout.heel_behind_ankle().value()
    }

    /// The posture of a scramble over `ground`, gone on by a step of `world`.
    pub fn scrambling_posture(&mut self, world: &World, s: &mut Scramble, ground: &impl Ground) -> Posture {
        let moved = s.moves;
        s.go_on(ground, world.settings().step.value());
        // A limb holds where it came down, not where it was sent.
        for k in 0..4 {
            if moved.get(k).copied().flatten().is_some()
                && s.moves.get(k).copied().flatten().is_none()
                && let (Some(at), Some(h)) = (self.scrambling_limb(world, k, s.right()), s.holds.get_mut(k))
            {
                *h = on_ground(ground, at);
            }
        }
        let mut posture = Posture::default();
        let Some(mut place) = self.body_over(s, ground) else { return posture };
        if let Some(now) = self.hips(world) {
            place.hips += ((place.hips - now) * CORRECTS).clamp_length_max(CORRECTS_MOST);
        }
        // And against the sway that there is.
        let (_, v) = self.centre_of_mass(world);
        let sway = v.dot(s.right()) * DAMPS;
        place.hips -= s.right() * det::clamp(sway, -DAMPS_MOST, DAMPS_MOST);
        // On the way down no hand bears yet: the hips go to where the weight, as it moves, stays over the soles.
        if s.down < 1.0 {
            let ahead = self.falls_ahead(world, s.way);
            place.hips -= s.way * det::clamp((ahead - OVER_SOLES) * BALANCES, -BALANCES_MOST, BALANCES_MOST);
            let aside = self.falls_ahead(world, s.right());
            place.hips -= s.right() * det::clamp(aside * BALANCES, -LEANS, LEANS);
        }
        let right = s.right();
        posture.set(Joint::Lumbar, self.upright.inverse() * place.trunk * self.upright);
        let targets: [Option<DVec3>; 4] = core::array::from_fn(|k| s.target(ground, k));
        for side in 0..2 {
            if let Some(free) = posture.free.get_mut(side) {
                *free = s.moves.get(2 + side).copied().flatten().is_some();
            }
            if let Some(toe) = targets.get(2 + side).copied().flatten() {
                self.scrambling_leg(world, side, toe, (&place, right), &mut posture);
            }
        }
        self.scrambling_arms(world, s, &targets, (&place, ground), &mut posture);
        self.scrambling_weight(world, s, &targets, &mut posture);
        posture
    }

    /// Where the body is to be.
    fn body_over(&self, s: &Scramble, ground: &impl Ground) -> Option<Place> {
        let right = s.right();
        let (a, b) = self.leg_lengths(Leg::of(0))?;
        let lift = self.layout.joint(Joint::AnkleLeft)?.anchor.y;
        // It leans over the foot that stays, the most in the middle of the other's move: from side to side once a cycle.
        let turn = core::f64::consts::TAU * (s.phase - STARTS[2] - 0.5 * MOVES + LEADS);
        let aside = if s.down < 1.0 { 0.0 } else { LEANS * det::cos(turn) };
        let toe = self.toe();
        let feet = on_ground(ground, s.from + s.way * s.gone);
        // The flatter it is, the farther down the hands are, and the hips and the trunk with them.
        let rise = on_ground(ground, feet + s.way * AHEAD).y - feet.y;
        let more = det::max(RISES - rise, 0.0);
        let high = HIPS - LOWER * more;
        let pelvis = PELVIS + FLATTER * more;
        let trunk = TRUNK + 0.5 * FLATTER * more;
        let tall = lift + (a + b) * (0.995 + (high - 0.995) * s.bent());
        let ahead = HIPS_AHEAD * s.bent() - BACKS * det::sin(core::f64::consts::PI * s.bent()) - toe;
        let hips = feet + s.way * ahead + right * aside + DVec3::Y * tall;
        Some(Place {
            hips,
            pelvis: DQuat::from_axis_angle(right, -pelvis * s.bent()),
            trunk: DQuat::from_axis_angle(right, -trunk * s.bent()),
        })
    }

    /// The leg on `side`, its toes to `toe`, from the body in its place.
    fn scrambling_leg(
        &self,
        world: &World,
        side: usize,
        toe: DVec3,
        (place, right): (&Place, DVec3),
        posture: &mut Posture,
    ) {
        let leg = Leg::of(side);
        let level = self.spawned.get(leg.foot.index()).copied().unwrap_or(DQuat::IDENTITY);
        let tipped = DQuat::from_axis_angle(right, TIPS);
        let lift = self.layout.joint(leg.ankle).map_or(0.0, |j| j.anchor.y);
        let way = DVec3::Y.cross(right);
        let ankle = toe + tipped * (DVec3::Y * lift - way * self.toe());
        let (Some(hip), Some(mid)) = (self.anchor(world, leg.hip), self.hips(world)) else { return };
        let pelvis = place.pelvis * self.upright;
        let now = self.body(Segment::Pelvis).and_then(|b| world.pose(b)).map_or(pelvis, |p| p.rotation);
        let hip = place.hips + pelvis * (now.inverse() * (hip - mid));
        let Some((h, k)) = self.bend_between(leg, hip, ankle).and_then(|b| self.bend_offsets_from(leg, b, pelvis))
        else {
            return;
        };
        posture.set(leg.hip, h);
        posture.set(leg.knee, k);
        if let Some(a) = self.foot_offset_from(leg, pelvis, h, k, tipped * level) {
            posture.set(leg.ankle, a);
        }
    }

    /// Where limb `k` is: a palm's grip point or a foot's toes, world.
    pub(crate) fn scrambling_limb(&self, world: &World, k: usize, right: DVec3) -> Option<DVec3> {
        if k < 2 {
            return self.grip_point(world, if k == 0 { Side::Left } else { Side::Right });
        }
        let leg = Leg::of(k - 2);
        let foot = world.pose(self.body(leg.foot)?)?.rotation * self.spawned.get(leg.foot.index())?.inverse();
        let lift = self.layout.joint(leg.ankle)?.anchor.y;
        Some(self.ankle(world, leg.ankle)? + foot * (DVec3::Y.cross(right) * self.toe() - DVec3::Y * lift))
    }

    /// The hips' middle, world.
    fn hips(&self, world: &World) -> Option<DVec3> {
        Some((self.anchor(world, Joint::HipLeft)? + self.anchor(world, Joint::HipRight)?) * 0.5)
    }

    /// Both arms, the palms flat on the slope, from the body in its place.
    fn scrambling_arms(
        &self,
        world: &World,
        s: &Scramble,
        targets: &[Option<DVec3>; 4],
        (place, ground): (&Place, &impl Ground),
        posture: &mut Posture,
    ) {
        let arm = Limb::arm(&self.layout);
        let Some(mid) = self.hips(world) else { return };
        let pelvis = place.pelvis * self.upright;
        let now = self.body(Segment::Pelvis).and_then(|b| world.pose(b)).map_or(pelvis, |p| p.rotation);
        for (k, side) in [Side::Left, Side::Right].into_iter().enumerate() {
            let (Some(at), Some(torso)) = (targets.get(k).copied().flatten(), self.torso(world, side)) else {
                continue;
            };
            // One that hangs over its hold, the body having rolled from it, goes back down from where the body is.
            let hangs = self.scrambling_limb(world, k, s.right()).is_some_and(|g| g.y > at.y + PALM + HANGS);
            let moving = hangs && s.down >= 1.0 || s.moves.get(k).copied().flatten().is_some();
            let torso = if moving {
                torso
            } else {
                let lumbar = place.hips + pelvis * (now.inverse() * (torso.lumbar - mid));
                let rotation = place.pelvis * place.trunk * self.turned();
                Torso {
                    rotation,
                    lumbar,
                    shoulder: lumbar + rotation * (torso.rotation.inverse() * (torso.shoulder - torso.lumbar)),
                }
            };
            let shoulder = torso.shoulder;
            let off = normal(ground, at, s.way);
            let steep = det::atan2(-off.dot(s.way), off.y);
            // From hanging at the sides to the slope as they bend down.
            let rest = shoulder - DVec3::Y * (0.95 * arm.reach());
            let reaches = if s.down >= 1.0 { 1.0 } else { s.bent() };
            let point = rest + (at + off * PALM - rest) * reaches;
            let point = shoulder + (point - shoulder).clamp_length_max(0.98 * arm.reach());
            let flat = core::f64::consts::FRAC_PI_2 + steep;
            let hand = |tip: f64| self.turned() * DQuat::from_rotation_z(reaches * flat - tip);
            let solved = (0..12).find_map(|n| {
                reach(&arm, side, &torso, &Grip { point, hand: hand(0.12 * f64::from(n)) }, Radians::new(0.0)).ok()
            });
            if let Some(mut r) = solved {
                r.lean = DQuat::IDENTITY;
                self.set_arm(side, &r, posture);
            }
            if let Some(b) = posture.bearing.get_mut(k) {
                *b = s.down >= 1.0 && s.moves.get(k).copied().flatten().is_none();
            }
        }
    }

    /// Shares the weight, straight up, between the limbs that hold.
    fn scrambling_weight(&self, world: &World, s: &Scramble, targets: &[Option<DVec3>; 4], posture: &mut Posture) {
        let weight = (kn_person_balance::lipm::Stance::of(&self.layout).mass.value() + self.carried_mass()) * G;
        let (com, _) = self.centre_of_mass(world);
        let mut holds = [false; 4];
        for (k, h) in holds.iter_mut().enumerate() {
            *h = s.moves.get(k).copied().flatten().is_none() && (k >= 2 || s.down >= 1.0);
        }
        // One that would have to pull is left out.
        for _ in 0..4 {
            let share = shares(targets, &holds, (com, s));
            let Some((worst, _)) =
                share.iter().enumerate().filter(|(_, f)| **f < 0.0).min_by(|a, b| a.1.total_cmp(b.1))
            else {
                for (k, f) in share.into_iter().enumerate() {
                    let Some(at) = targets.get(k).copied().flatten().filter(|_| f > 0.0) else { continue };
                    if let Some(slot) = k.checked_sub(2).and_then(|i| posture.feet.get_mut(i)) {
                        *slot = Some(Support::up(at, f * weight));
                    } else if let Some(slot) = posture.hands.get_mut(k) {
                        *slot = Some((at, DVec3::Y * (f * weight)));
                    }
                }
                return;
            };
            if let Some(h) = holds.get_mut(worst) {
                *h = false;
            }
        }
    }
}

/// What share of the weight each of the limbs that `hold` at `targets` bears: the least pushes that sum to it and turn nothing about `com`.
fn shares(targets: &[Option<DVec3>; 4], hold: &[bool; 4], (com, s): (DVec3, &Scramble)) -> [f64; 4] {
    let arm = |k: usize| {
        let at = targets.get(k).copied().flatten().filter(|_| hold.get(k) == Some(&true))?;
        Some(DVec3::new(1.0, (at - com).dot(s.way), (at - com).dot(s.right())))
    };
    let arms: [Option<DVec3>; 4] = core::array::from_fn(arm);
    // A little is added so that two that hold still have an answer: the moment that they cannot take is left.
    let mut m = DMat3::from_diagonal(DVec3::new(1e-6, 1e-4, 1e-4));
    for a in arms.iter().flatten() {
        m += DMat3::from_cols(*a * a.x, *a * a.y, *a * a.z);
    }
    let l = m.inverse() * DVec3::X;
    arms.map(|a| a.map_or(0.0, |a| a.dot(l)))
}
