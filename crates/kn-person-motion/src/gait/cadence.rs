//! Step length and cadence from the walking speed.

use kn_math::det;
use kn_units::{Meters, MetersPerSecond, Seconds};

/// The walk ratio, step length over cadence, over the stature, (m / (steps/min)) / m: adults hold the ratio of
/// step length to cadence near 0.0064 m·min across their walking speeds (Sekiya & Nagasaki, "Reproducibility of the
/// walking patterns of normal young adults", *Gait & Posture* 7, 1998; the figure from memory, to verify), here over
/// a 1.755 m stature (estimate: the ratio taken to scale with height).
pub const WALK_RATIO: f64 = 0.0064 / 1.755;
/// The share of a step time the swing foot is in the air: swing is about 40 % of the gait cycle and a step half the
/// cycle (Perry & Burnfield, *Gait Analysis*, 2nd ed., 2010).
const SWING_SHARE: f64 = 0.8;
/// The longest swing, s: a swing's time changes little with speed, the stance taking up a slower cadence (Perry &
/// Burnfield 2010's free walk: 40 % of a 1.1 s cycle; estimate, `docs/decisions.md` §416).
const LONGEST_SWING: f64 = 0.44;
/// The highest walking Froude number `v² / (g l)`: people change to a run near 0.5 (Alexander, "Optimization and
/// gaits in the locomotion of vertebrates", *Physiol. Rev.* 69, 1989).
const FROUDE: f64 = 0.5;
/// The leg's length over the stature, for the Froude number: the hip's height, 0.53 H (Winter 2009).
const LEG: f64 = 0.53;
/// The slowest walk the walk ratio is used down to, m/s (estimate, §415): slower is a shuffle of the same steps.
const SLOWEST: f64 = 0.3;
/// Standard gravity, m/s².
const G: f64 = 9.806_65;

/// A steady walk's step.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cadence {
    /// The speed it walks at, after the walking limit.
    pub speed: MetersPerSecond,
    /// One step, ankle to ankle along the heading.
    pub length: Meters,
    /// One step's time, footfall to footfall.
    pub time: Seconds,
    /// The swing foot's time in the air.
    pub swing: Seconds,
    /// The time both feet are down, the rest of the step.
    pub double: Seconds,
}

impl Cadence {
    /// The fastest walk of a person of stature `stature`, at the walking Froude limit.
    #[must_use]
    pub fn fastest(stature: Meters) -> MetersPerSecond {
        MetersPerSecond::new(det::sqrt(FROUDE * G * LEG * stature.value()))
    }

    /// The step at `speed` for a person of stature `stature`: the cadence `c = √(60 v / r)` steps a minute and the
    /// step `r c` from the walk ratio `r`, the speed held between a slow walk and the walking limit.
    #[must_use]
    pub fn at(speed: MetersPerSecond, stature: Meters) -> Self {
        let h = det::max(stature.value(), 0.5);
        let v = det::clamp(speed.value(), SLOWEST, Self::fastest(stature).value());
        let ratio = WALK_RATIO * h;
        let per_minute = det::sqrt(60.0 * v / ratio);
        let time = 60.0 / per_minute;
        Self {
            speed: MetersPerSecond::new(v),
            length: Meters::new(ratio * per_minute),
            time: Seconds::new(time),
            swing: Seconds::new(det::min(SWING_SHARE * time, LONGEST_SWING)),
            double: Seconds::new(time - det::min(SWING_SHARE * time, LONGEST_SWING)),
        }
    }
}
