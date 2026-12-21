//! What an emptying reserve does to the body: the player slows and weakens, never collapses.

use kn_math::det;
use kn_units::{Hertz, MetersPerSecond, Watts};

/// The exertion where the effects start (`person-physiology-camera.md` §1.1).
const FROM: f64 = 0.5;
/// The sprint's speed, rested (§2.3).
const SPRINT: f64 = 5.2;
/// The top speed spent: a brisk walk (§1.1).
const SPENT_SPEED: f64 = 1.6;
/// Strength spent: peak joint torques and grip taper to 65 %, never to nothing (§1.1).
const SPENT_STRENGTH: f64 = 0.65;
/// Breathing at rest and near the sprint's metabolic rate, breaths a second: about 12 and 45 a minute (estimates,
/// `docs/decisions.md` §461; no public source in hand for the curve between).
const BREATH_REST: f64 = 0.2;
/// Breathing at the sprint.
const BREATH_HARD: f64 = 0.75;
/// The metabolic rates the breathing curve runs between, W.
const BREATH_FROM: f64 = 120.0;
/// The top of the breathing curve, about the sprint, W.
const BREATH_TO: f64 = 1_900.0;

/// How fatigue limits the body, from the exertion `f = 1 − W′_rem / W′_max`.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Effects {
    /// The fastest the person can move.
    pub top_speed: MetersPerSecond,
    /// The share of the rested peak joint torques and grip force available, 0.65 to 1.
    pub strength: f64,
    /// How strongly the hands' aim trembles, 0 to 1, for the hands' animation and the aim's sway.
    pub tremor: f64,
}

impl Effects {
    /// The effects at exertion `exertion`: none up to a half-spent reserve, then a smooth taper (a smoothstep in
    /// the exertion from 0.5 to 1) of the top speed from the 5.2 m/s sprint to a 1.6 m/s brisk walk and of the
    /// strength to 65 %.
    #[must_use]
    pub fn of(exertion: f64) -> Self {
        let x = det::clamp((exertion - FROM) / (1.0 - FROM), 0.0, 1.0);
        let s = x * x * (3.0 - 2.0 * x);
        Self {
            top_speed: MetersPerSecond::new(SPRINT + (SPENT_SPEED - SPRINT) * s),
            strength: 1.0 + (SPENT_STRENGTH - 1.0) * s,
            tremor: s,
        }
    }
}

/// The breathing rate at a metabolic rate `metabolic`, for the breath's sound and the cold's mist: linear from about
/// 12 breaths a minute at rest to about 45 near the sprint.
#[must_use]
pub fn breathing(metabolic: Watts) -> Hertz {
    let x = det::clamp((metabolic.value() - BREATH_FROM) / (BREATH_TO - BREATH_FROM), 0.0, 1.0);
    Hertz::new(BREATH_REST + (BREATH_HARD - BREATH_REST) * x)
}
