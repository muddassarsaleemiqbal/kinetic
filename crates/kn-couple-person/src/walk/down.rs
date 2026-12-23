//! Walking down (`docs/decisions.md` §800): the stance knee yields so the front foot reaches the lower ground in time.
//!
//! - **Why it fell.** Over a straight stance leg the hip stands as high as on level ground, and the front foot, stepping
//!   to ground that lies `d` lower, does not reach it until the hip has come forward and down over the ankle: 0.2 to
//!   0.3 s late at 1 in 5. The body, an inverted pendulum, runs ahead of its foot as `e^{ωt}` meanwhile, and each step
//!   began faster than the last.
//! - **The knee.** At touchdown the hip must stand low enough that a front leg near its whole length reaches the footfall:
//!   with `(1 − σ)` of the step's run `s` still ahead of the hip, `y* = √(L² − ((1 − σ) s)²) − d` over the stance ankle.
//!   Before it, the hip may stand higher by [`Way::sinks`] a second of the time left. The knee's extensors take up the
//!   fall's work, as people's do going downhill (Lay, Hass & Gregor, "The effects of sloped surfaces on locomotion", *J.
//!   Biomech.* 39, 2006), so the slope's pull is not asked of the centre of pressure, which it would take past the toes.
//! - **The rest.** The pelvis leans back, the feet are put nearer each other and come down later, the capture point is brought less far
//!   past the footfall and the centre of pressure is held further ahead. All by [`share`], none on gentle ground.
//!   Searched for in the engine over random slopes.

use kn_math::{DVec3, det};
use kn_person_motion::gait::SwingPath;

use super::lift::{Climb, RAMP, STEPS};
use crate::step::flat;

/// The pitch down at which walking down begins, and the further pitch at which it is whole (estimates, §800).
const FROM: f64 = 0.03;
const WHOLE: f64 = 0.05;

/// What a way down asks of the walk, each by [`share`] of its pitch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Way {
    /// How much of the step's run the hip has come over at touchdown.
    pub(super) over: f64,
    /// How long the front leg reaches then, over its whole length.
    pub(super) reaches: f64,
    /// How fast the hip is let down before it, m/s.
    pub(super) sinks: f64,
    /// How the stance knee takes the way up.
    pub(super) climbs: Climb,
    /// The pelvis's lean forward over the pitch down, rad per unit pitch (negative back).
    pub(super) leans: f64,
    /// The share of the slope's pull not asked of the centre of pressure ([`super::pitch`]).
    pub(super) eased: f64,
    /// How much longer the swing takes, over its time on level ground.
    pub(super) slower: f64,
    /// How far the capture point's goal moves back, and the centre of pressure ahead, m.
    pub(super) held_back: f64,
    pub(super) ahead: f64,
}

/// Down a slope (§800).
pub(crate) const SLOPE: Way = Way {
    climbs: RAMP,
    over: 0.606,
    reaches: 0.99,
    sinks: 0.912,
    leans: -0.517,
    eased: 1.0,
    slower: 0.206,
    held_back: 0.0657,
    ahead: 0.0773,
};
/// How much nearer each other across the heading the feet are put down a slope, m (§800).
const NARROWER: f64 = 0.0586;

/// How far a pitch `k` lies from level to a walk down, 0 to 1.
pub(super) fn share(k: f64) -> f64 {
    det::clamp((-k - FROM) / WHOLE, 0.0, 1.0)
}

/// How much nearer each other the feet are put down a pitch `k`, m.
pub(super) fn narrower(k: f64) -> f64 {
    NARROWER * share(k)
}

impl Way {
    /// What the swing along `path` asks: a stair's tread, up a face, or a slope.
    pub(super) fn of(path: &SwingPath) -> Self {
        if path.tread.is_some() {
            super::treads::TREADS
        } else if path.slope > super::lift::SLOPED {
            SLOPE
        } else {
            Self { climbs: STEPS, ..SLOPE }
        }
    }

    /// The hip's height over the stance ankle at `a` that lets a front leg `full` long reach the footfall `to` (its
    /// ankle) `left` s from now, m: never higher than a straight stance leg holds it.
    pub(super) fn hip_height(&self, (a, to): (DVec3, DVec3), full: f64, left: f64) -> f64 {
        let run = (1.0 - self.over) * flat(to - a).length();
        let front = self.reaches * full;
        let low = det::sqrt(det::max(front * front - run * run, 0.0)) - (a.y - to.y);
        det::min(low + self.sinks * left, full)
    }

    /// The swing's time down a pitch `k`, over the planned one.
    pub(super) fn slower(&self, k: f64) -> f64 {
        1.0 + self.slower * share(k)
    }

    /// How far the capture point's goal and the centre of pressure move along the heading down a pitch `k`, m.
    pub(super) fn shifts(&self, k: f64) -> (f64, f64) {
        (-self.held_back * share(k), self.ahead * share(k))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// On level ground nothing changes; 1 in 5 down, the hip stands low enough at touchdown that a straight front leg
    /// reaches the footfall, and earlier in the swing higher.
    #[test]
    fn the_hip_comes_down_in_time() {
        assert_eq!((share(0.0), share(0.2), share(-0.2)), (0.0, 0.0, 1.0));
        assert_eq!((narrower(0.0), SLOPE.slower(0.0), SLOPE.shifts(0.0)), (0.0, 1.0, (0.0, 0.0)));
        let (a, to, full) = (DVec3::ZERO, DVec3::new(0.5, -0.1, 0.0), 0.86);
        let y = SLOPE.hip_height((a, to), full, 0.0);
        let hip = DVec3::new(SLOPE.over * 0.5, y, 0.0);
        assert!(((hip - to).length() - SLOPE.reaches * full).abs() < 1e-12, "{y}");
        assert!(SLOPE.hip_height((a, to), full, 0.05) > y);
        assert_eq!(SLOPE.hip_height((a, to), full, 1.0), full);
    }
}
