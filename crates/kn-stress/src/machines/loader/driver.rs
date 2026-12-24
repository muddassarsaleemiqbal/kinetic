//! Its driver on the Y that loaders work in: into the pile, back out folding, on to where it tips, back, and into the pile again.
//!
//! The Y's two arms start at one place, where it turns from backing to going ahead. Each is an eighth of a circle and then a line: one to the
//! pile, one to the tip, square to the first. He holds the front axle on it as a dump truck's driver holds his lane
//! (`machines::dumper`), folding for the arc's own turn and for what he is off it.

use core::f64::consts::{FRAC_PI_2, FRAC_PI_4};

use kn_math::DVec3;
use kn_physics::Pose;

use super::build::{FOLD, PIVOT};
use super::geometry::ARM_RANGE;
use super::machine::{Hands, Reading};

/// How near to where he means to stop he takes his foot off, m.
const NEAR: f64 = 0.3;
/// The Y's foot, x and z, m, its arcs' radius, how far down the tip's arm he stops before there is a heap, m, and the least that it is worth
/// going down it for.
const FOOT: [f64; 2] = [-5.243, 1.757];
const ROUND: f64 = 6.0;
const STOP: f64 = 10.7;
const LEAST: f64 = 6.5;
/// How far down the pile's arm he looks for more of it, m.
const GONE: f64 = 23.0;
/// How far short of the heap at the tip he stops his front axle, m.
const TYRES: f64 = 1.0;
/// How far behind the foot he comes onto the Y's line from elsewhere, m, on what circle, m, and how far off it, m, and askew, rad, he is on it.
const BEHIND: f64 = 6.0;
const CIRCLE: f64 = 5.5;
const OFF: [f64; 2] = [0.8, 0.35];
/// The steps he thinks a way through in, m.
const PACE: f64 = 0.1;
/// The length over which he takes out what he is off his way, m.
const LOOK: f64 = 3.0;
/// How long before a turn he begins to fold for it, s: about what the frames take to fold half as far as they go for it.
const FOLDS: f64 = 0.6;
/// His speeds, m/s: between, into the pile, and as he comes near a stop, for each metre left.
const GOES: f64 = 2.4;
const PUSHES: f64 = 1.7;
const EASES: f64 = 0.8;
/// How far short of a truck's middle line he stops his front axle, m, so that his bucket comes over it and his tyres not against its own; how
/// far down the arm he waits for one; and how far short of it he stays till his arms are up.
const BESIDE: f64 = 2.55;
const WAITS: f64 = 3.0;
const SHORT: f64 = 1.8;
/// The groups he has the box in for the pile, slower than this, m/s, and between.
const GROUPS: [usize; 3] = [0, 1, 3];
const SLOW: f64 = 1.5;
/// How fast he has the engine run with his foot on the brake and his hand on the arms' lever, as a share of its rated speed.
const REVS: f64 = 0.85;
/// The arms' angles to carry at and to tip at, rad; the bucket rolled back full, as it is carried, and tipped.
const CARRIES: f64 = -0.50;
const TIPS: f64 = 0.45;
/// The arms all the way up, over a truck's side.
const OVER: f64 = 0.82;
const ROLLED: f64 = 0.72;
const CARRIED: f64 = 0.5;
const TIPPED: f64 = -0.70;
/// How full of the pile, kg, he has it before he lifts, and with how little he goes back from the tip.
const BITES: f64 = 1_200.0;
const EMPTY: f64 = 250.0;
/// How far he rolls it back while it still goes in faster than this, m/s, of the lever's whole way.
const EASY: (f64, f64) = (0.3, 0.5);
/// The longest he works at one bucketful or at its tipping, s.
const PATIENCE: f64 = 9.0;

/// What he is at.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Leg {
    /// Lowering the bucket to the ground where he stands.
    #[default]
    Lower,
    /// Going at the pile.
    In,
    /// Filling the bucket.
    Fill,
    /// Backing out of the pile.
    Out,
    /// Going to the tip, the arms coming up.
    Over,
    /// Tipping.
    Tip,
    /// Backing away from it, the arms going down.
    Away,
    /// Coming to the Y from wherever he is: first to a place behind its foot, then ahead onto it.
    Back,
    /// The same, on the last stretch.
    Onto,
    /// Done: the pile is gone, or there is no more room at the tip.
    Done,
}

/// Where he tips.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Tip {
    /// On the ground, onto the heap whose toe lies so far down the tip's arm, m, or where there is none yet.
    Heap(Option<f64>),
    /// Into a truck whose middle line lies so far down it, m, or that is still to come.
    Truck(Option<f64>),
}

impl Tip {
    /// How far down the arm he stops, how high he has his arms there, rad, and whether he may tip.
    fn stop(self) -> (f64, f64, bool) {
        match self {
            // His front tyres stop short of the heap's toe, and his bucket reaches in over it.
            Self::Heap(toe) => (toe.map_or(STOP, |t| (t - TYRES).min(STOP)), TIPS, true),
            Self::Truck(Some(middle)) => (middle - BESIDE, OVER, true),
            Self::Truck(None) => (WAITS, CARRIES, false),
        }
    }
}

/// How far down the tip's arm, past its arc, the line at `z` lies, m: [`tips_at`]'s inverse.
#[must_use]
pub fn down_to(z: f64) -> f64 {
    tips_at(0.0, 0.0)[1] - z
}

/// The driver.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Driver {
    /// What he is at, and for how long, s.
    pub leg: Leg,
    /// That time.
    since: f64,
    /// The side of the Y's line whose circle he comes back to it on, 1 its left; nought while he does not.
    side: f64,
    /// The bucketfuls he has tipped.
    pub tipped: u32,
}

/// Where a pose is on one arm of the Y: how far along from its foot, m, how far off to the left, m, how far its heading is to the left of the
/// arm's, rad, and the arm's own turn where he looks, 1/m, left positive.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Off {
    along: f64,
    aside: f64,
    askew: f64,
    turn: f64,
}

/// `p`, whose heading is `heading` rad left of `x`, against the arm that turns `way`: 1 to the left, to the tip; −1 to the right, to the pile.
/// He looks `lead` m on for its turn, as the frames take that long to fold.
fn off(p: DVec3, (heading, lead): (f64, f64), way: f64) -> Off {
    // On the ground with `u` along x and `w` to the left, against z.
    let (u, w) = (p.x - FOOT[0], FOOT[1] - p.z);
    let (s, c) = (libm::sin(FRAC_PI_4), libm::cos(FRAC_PI_4));
    let (ahead, left) = (u * c + w * s, w * c - u * s);
    // The arc's middle lies `ROUND` to the side it turns to.
    let angle = libm::atan2(ahead, ROUND - way * left);
    let (along, aside, bearing) = if ahead <= 0.0 {
        (ahead, left, 0.0)
    } else if angle < FRAC_PI_4 {
        let out = libm::hypot(ahead, ROUND - way * left);
        (ROUND * angle, way * (ROUND - out), way * angle)
    } else {
        let end = [ROUND * s, way * ROUND * (1.0 - c)];
        let (a, l) = (ahead - end[0], left - end[1]);
        (ROUND * FRAC_PI_4 + a * c + way * l * s, l * c - way * a * s, way * FRAC_PI_4)
    };
    let turns = (0.0..ROUND * FRAC_PI_4).contains(&(along + lead));
    let turn = if turns { way / ROUND } else { 0.0 };
    let askew = libm::remainder(heading - FRAC_PI_4 - bearing, core::f64::consts::TAU);
    Off { along, aside, askew, turn }
}

/// How far to fold, coming from `p` with that `heading`, to run onto the Y's line [`BEHIND`] its foot on a circle beside it, on its left for `side` 1
/// and on its right for −1: along the circle's tangent to where that touches it, then round it.
fn round(p: DVec3, heading: f64, side: f64) -> f64 {
    let (s, c) = (libm::sin(FRAC_PI_4), libm::cos(FRAC_PI_4));
    let (u, w) = (FOOT[0] - BEHIND * c - side * CIRCLE * s - p.x, p.z - FOOT[1] - BEHIND * s + side * CIRCLE * c);
    let far = libm::hypot(u, w) / CIRCLE;
    // Within the circle he goes out of it a little as he goes round.
    let lean = if far > 1.0 { libm::asin(1.0 / far) } else { FRAC_PI_2 + 1.0 - far };
    let miss = libm::remainder(libm::atan2(w, u) - side * lean - heading, core::f64::consts::TAU);
    let turns = if far < 1.1 { side * 2.0 * libm::atan(PIVOT / CIRCLE) } else { 0.0 };
    (turns + 1.5 * miss).clamp(-FOLD, FOLD)
}

/// How far he would drive back to the Y so on that `side`, m, by the turn that each fold gives, `κ = tan(φ/2) / PIVOT`: he takes the shorter way.
fn way_back(mut p: DVec3, mut heading: f64, side: f64) -> f64 {
    let mut gone = 0.0;
    while gone < 100.0 {
        let o = off(p, (heading, 0.0), -1.0);
        if o.along < -2.0 && o.aside.abs() < OFF[0] && o.askew.abs() < OFF[1] {
            break;
        }
        heading += PACE * libm::tan(0.5 * round(p, heading, side)) / PIVOT;
        p += DVec3::new(libm::cos(heading), 0.0, -libm::sin(heading)) * PACE;
        gone += PACE;
    }
    gone
}

/// How far to fold to come onto the arm from `o`, going `way`, ahead or back: the turn `κ` that takes both misses out as a critically damped lag
/// over [`LOOK`] (`machines::dumper`), and the fold `φ` whose front axle runs on `κ = tan(φ/2) / PIVOT`.
fn fold(o: &Off, way: f64) -> f64 {
    let turn = o.turn - o.aside / (LOOK * LOOK) - 2.0 * way * o.askew / LOOK;
    (2.0 * libm::atan(turn * PIVOT)).clamp(-FOLD, FOLD)
}

/// How fast he goes back and forth, m/s; how far toward his line he turns for each metre he is off it, rad, and his fold for each radian he looks the wrong way.
const SHUTTLES: f64 = 2.5;
const COMES: f64 = 0.15;
const TURNS_TO: f64 = 0.8;

/// A driver who goes back and forth along x on a line, his bucket carried empty.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Shuttle {
    /// The ends of his way, x of his front axle, and the line's z, m.
    ends: [f64; 2],
    line: f64,
    /// 1 going ahead, −1 going back.
    way: f64,
}

impl Shuttle {
    /// Between `ends` along x on the line at `line`, ahead first.
    #[must_use]
    pub const fn new(ends: [f64; 2], line: f64) -> Self {
        Self { ends, line, way: 1.0 }
    }

    /// What he does with the loader at `r`, its front frame at `front`.
    pub fn drive(&mut self, front: Pose, r: &Reading) -> Hands {
        let [near, far] = self.ends;
        if front.position.x > far {
            self.way = -1.0;
        } else if front.position.x < near {
            self.way = 1.0;
        }
        let ahead = front.rotation * DVec3::X;
        let looks = libm::atan2(-ahead.z, ahead.x);
        let off = (front.position.z - self.line).clamp(-3.0, 3.0);
        let levers = [toward(CARRIES, r.arms), toward(CARRIED, r.tilt)];
        // He goes once his bucket is off the ground.
        let low = r.arms < CARRIES - 0.1;
        Hands {
            speed: (!low).then_some(self.way * SHUTTLES),
            revs: if low { REVS } else { 0.0 },
            fold: (TURNS_TO * (COMES * off - self.way * looks)).clamp(-FOLD, FOLD),
            levers,
            group: GROUPS[1],
            ..Hands::default()
        }
    }
}

/// A lever toward `want` from `now`.
fn toward(want: f64, now: f64) -> f64 {
    let miss = want - now;
    if miss.abs() < 0.01 { 0.0 } else { (8.0 * miss).clamp(-1.0, 1.0) }
}

/// The place `along` down the tip's arm, past its arc, and `aside` to its left, x and z, m.
#[must_use]
pub fn tips_at(along: f64, aside: f64) -> [f64; 2] {
    let (s, c) = (libm::sin(FRAC_PI_4), libm::cos(FRAC_PI_4));
    // The arm runs against z from the arc's end, half its chord's turn off the foot's own way.
    let on = along - ROUND * FRAC_PI_4;
    let end = [ROUND * s, ROUND * (1.0 - c)];
    let (u, w) = (end[0] * c - end[1] * s, end[0] * s + end[1] * c);
    [FOOT[0] + u - aside, FOOT[1] - w - on]
}

/// The heap at the tip as he sees it: how far down the arm its toe lies, m, or nowhere yet, by what `over` says of the ground at x and z.
pub fn toe(over: impl Fn(f64, f64) -> bool) -> Option<f64> {
    (0..64).map(|k| LEAST - 1.0 + 0.125 * f64::from(k)).find(|&along| {
        [-0.9, 0.0, 0.9].into_iter().any(|aside| {
            let [x, z] = tips_at(along, aside);
            over(x, z)
        })
    })
}

impl Driver {
    /// How long he has been at what he is at, s.
    #[must_use]
    pub const fn since(&self) -> f64 {
        self.since
    }

    /// He has the levers again, wherever the machine is: he comes back to the Y.
    pub const fn comes_back(&mut self) {
        (self.leg, self.since, self.side) = (Leg::Back, 0.0, 0.0);
    }

    /// What he turns to now, if he has done with what he was at: from the instruments at `r`, where the machine is on the way to the pile and on
    /// that to the tip, and what is `at` the tip.
    fn goes_on(&self, r: &Reading, (pile, tip): (&Off, &Off), at: Tip) -> Option<Leg> {
        let (stop, high, may) = at.stop();
        let off_it = pile.aside.abs() > OFF[0] || pile.askew.abs() > OFF[1];
        let astray = pile.aside.abs() > 2.0 * OFF[0] || pile.askew.abs() > 1.5 * OFF[1];
        match self.leg {
            Leg::Lower if self.since > 1.5 && r.arms < ARM_RANGE[0] + 0.03 => Some(Leg::In),
            Leg::In if pile.along > GONE => Some(Leg::Done),
            Leg::In if r.load > BITES && pile.along > ROUND * FRAC_PI_4 => Some(Leg::Fill),
            Leg::Fill if r.tilt > ROLLED || self.since > PATIENCE => Some(Leg::Out),
            Leg::Out if pile.along < 0.1 => Some(if astray { Leg::Back } else { Leg::Over }),
            Leg::Over if stop < LEAST && matches!(at, Tip::Heap(_)) => Some(Leg::Done),
            Leg::Over if may && tip.along > stop - NEAR && r.speed.abs() < 0.1 && r.arms > high - 0.05 => {
                Some(Leg::Tip)
            }
            Leg::Tip if r.load < EMPTY || self.since > PATIENCE => Some(Leg::Away),
            Leg::Away if tip.along < 0.1 => Some(if astray { Leg::Back } else { Leg::In }),
            Leg::Back if pile.along < -2.0 && !off_it => Some(Leg::Onto),
            Leg::Onto if pile.along > -0.2 => Some(if off_it {
                Leg::Back
            } else if r.load > BITES {
                Leg::Over
            } else {
                Leg::In
            }),
            _ => None,
        }
    }

    /// What he does next with the loader's front frame at `front` and its instruments at `r`, the heap or the truck `at` the tip, `h` s on.
    pub fn drive(&mut self, front: Pose, r: &Reading, at: Tip, h: f64) -> Hands {
        self.since += h;
        let ahead = front.rotation * DVec3::X;
        let axle = front.position + ahead * 0.30;
        let heading = libm::atan2(-ahead.z, ahead.x);
        let looks = (heading, FOLDS * r.speed);
        let pile = off(axle, looks, -1.0);
        let tip = off(axle, looks, 1.0);
        let (stop, high, may) = at.stop();
        // Going back his rear axle leads, and he holds that on the way: the front one, behind it, would swing out first at every fold.
        let behind = heading - r.fold;
        let way = |heading: f64| DVec3::new(libm::cos(heading), 0.0, -libm::sin(heading)) * PIVOT;
        let leads = axle - way(heading) - way(behind);
        let backs = |arm: f64| fold(&off(leads, (behind, FOLDS * r.speed), arm), -1.0);
        let next = self.goes_on(r, (&pile, &tip), at);
        if let Some(next) = next {
            self.tipped += u32::from(next == Leg::Away);
            (self.leg, self.since, self.side) = (next, 0.0, 0.0);
        }
        let digs = [toward(ARM_RANGE[0] + 0.004, r.arms), toward(0.0, r.tilt)];
        let carried = [toward(CARRIES, r.arms), toward(CARRIED, r.tilt).max(0.0)];
        let between = Hands { group: GROUPS[2], ride: true, ..Hands::default() };
        let back = |left: f64| Some(-(EASES * left + 0.8).min(GOES));
        let hands = match self.leg {
            Leg::Lower => Hands { levers: digs, ..Hands::default() },
            Leg::In => Hands {
                speed: Some(if pile.along > ROUND * FRAC_PI_4 { PUSHES } else { GOES }),
                fold: fold(&pile, 1.0),
                levers: digs,
                group: if pile.along < ROUND * FRAC_PI_4 { GROUPS[2] } else { GROUPS[0] },
                locked: true,
                ..Hands::default()
            },
            // He pushes on and lifts, which puts the load on his front tyres, rolls it back a little while it goes in and all the way as the pile stops
            // it, and eases his foot as it comes to a stand, so that it does not spin.
            Leg::Fill => Hands {
                speed: Some(if r.speed < 0.25 { 0.9 } else { PUSHES }),
                fold: fold(&pile, 1.0),
                levers: [1.0, if r.speed > EASY.1 { EASY.0 } else { 1.0 }],
                group: GROUPS[0],
                locked: true,
                ..Hands::default()
            },
            Leg::Out => Hands { speed: back(pile.along), fold: backs(-1.0), levers: carried, ..between },
            Leg::Over => {
                // Beside a truck he waits for his arms to come up over its side.
                let low = high > TIPS && r.arms < high - 0.1;
                let left = stop - NEAR - tip.along - if low { SHORT } else { 0.0 };
                let speed = (left > 0.0).then(|| (EASES * left + 0.4).min(GOES));
                let up = if may && tip.along > 1.5 { toward(high, r.arms) } else { carried[0] };
                Hands {
                    speed,
                    fold: fold(&tip, 1.0),
                    levers: [up, carried[1]],
                    ride: up == 0.0,
                    revs: if speed.is_none() { REVS } else { 0.0 },
                    ..between
                }
            }
            Leg::Tip => {
                // He knocks it against its stop to shake the last out.
                let shakes = r.tilt < TIPPED && libm::fmod(self.since, 0.6) < 0.3;
                Hands {
                    speed: None,
                    revs: REVS,
                    levers: [toward(high, r.arms), if shakes { 1.0 } else { -1.0 }],
                    ride: false,
                    ..between
                }
            }
            Leg::Away => {
                let down = if stop - tip.along > 2.0 { digs } else { [0.0, digs[1]] };
                Hands { speed: back(tip.along), fold: backs(1.0), levers: down, ride: false, ..between }
            }
            Leg::Back => {
                if self.side == 0.0 {
                    let [left, right] = [1.0, -1.0].map(|side| way_back(axle, heading, side));
                    self.side = if left < right { 1.0 } else { -1.0 };
                }
                Hands { speed: Some(GOES), fold: round(axle, heading, self.side), levers: carried, ..between }
            }
            Leg::Onto => Hands { speed: Some(GOES), fold: fold(&pile, 1.0), levers: carried, ..between },
            Leg::Done => Hands { levers: digs, ..Hands::default() },
        };
        // Slowly he goes in a low group, or his engine has not the revs to pull him along.
        let slow = hands.speed.is_some_and(|v| v.abs() < SLOW);
        Hands { group: if slow { hands.group.min(GROUPS[1]) } else { hands.group }, ..hands }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// By hand: the pile's arm comes onto the line z = 0 at x = −1, looking along x, and the tip's onto x = −3.486 at z = −2.486, looking against z.
    #[test]
    fn the_y_joins_its_arcs_and_lines() {
        let quarter = ROUND * FRAC_PI_4;
        let o = off(DVec3::new(1.0, 1.0, 0.2), (0.1, 0.0), -1.0);
        assert!(
            (o.along - quarter - 2.0).abs() < 0.01 && (o.aside + 0.2).abs() < 0.01 && (o.askew - 0.1).abs() < 1e-9,
            "{o:?}"
        );
        let o = off(DVec3::new(-3.786, 1.0, -4.486), (FRAC_PI_2, 0.0), 1.0);
        assert!(
            (o.along - quarter - 2.0).abs() < 0.01 && (o.aside - 0.3).abs() < 0.01 && o.askew.abs() < 1e-9,
            "{o:?}"
        );
        let [x, z] = tips_at(quarter + 2.0, 0.3);
        assert!((x + 3.786).abs() < 0.01 && (z + 4.486).abs() < 0.01, "{x} {z}");
        assert!((down_to(z) - quarter - 2.0).abs() < 1e-9);
        let o = off(DVec3::new(FOOT[0], 1.0, FOOT[1]), (FRAC_PI_4, 0.0), 1.0);
        assert!(o.along.abs() < 1e-9 && o.aside.abs() < 1e-9 && o.askew.abs() < 1e-9, "{o:?}");
    }

    /// A machine that only follows its fold, `κ = tan(φ/2) / PIVOT`, comes back onto the Y's line from anywhere on the yard, whichever way it faces.
    #[test]
    fn he_comes_back_to_the_y_from_anywhere() {
        for (x, z, heading) in
            [(0.0, -9.0, 1.5), (-12.0, 0.0, -0.6), (-3.0, 8.0, 3.0), (3.0, 0.0, 0.0), (-5.2, 1.8, -2.4)]
        {
            let gone = [1.0, -1.0].map(|side| way_back(DVec3::new(x, 1.0, z), heading, side));
            // No way is longer than there and once round.
            let far = libm::hypot(x - FOOT[0], z - FOOT[1]);
            let most = far + BEHIND + core::f64::consts::TAU * CIRCLE;
            assert!(gone[0].min(gone[1]) < most, "{x} {z} {heading}: {gone:?} m");
        }
    }
}
