//! Each kind of lunge's gains, leans and times, as the search found them, to three figures (`docs/decisions.md` §539).

use super::Kind;

/// A lunge's numbers.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Tuning {
    /// The reference's natural frequency along the ground, rad/s, critically damped.
    pub along: f64,
    /// Its natural frequency up, rad/s.
    pub up: f64,
    /// The reference's greatest acceleration, m/s².
    pub fastest: f64,
    /// How far past the front ankle the centre of mass is brought on both feet, m.
    pub over: f64,
    /// How far past it on the front foot alone, m.
    pub alone: f64,
    /// How far toward the rear foot across the heading on the front foot alone, m.
    pub inward: f64,
    /// The share of the way over the front foot at which the rise begins, and at which it asks its whole height.
    pub rise: [f64; 2],
    /// The centre of mass's height standing up, over its quiet standing height.
    pub height: f64,
    /// The spring from the body to the reference: natural frequency, rad/s, and damping ratio.
    pub body: [f64; 2],
    /// The spring from the pelvis to its lean: natural frequency, rad/s, and damping ratio.
    pub pelvis: [f64; 2],
    /// The pelvis's lean while the weight passes, rad, and how fast the lean changes, rad/s.
    pub lean: [f64; 2],
    /// The trunk's further lean at the lumbar, over the pelvis's.
    pub trunk: f64,
    /// The legs' drives while they bear: the share of their standing stiffness, and the damping ratio.
    pub legs: [f64; 2],
    /// The lever a missed moment is weighed over, m ([`kn_person_balance::lipm::Push::lever`]).
    pub lever: f64,
    /// How far inside the front ankle across the heading the capture point may stand when the rear foot lifts, m.
    pub inside: f64,
    /// How much more a missed push across the heading counts than one along it.
    pub heed: f64,
    /// The front foot's least load, N, so it stays where it landed.
    pub press: f64,
    /// How far past the front heel's reach the capture point stands when the rear foot lifts, m.
    pub lifts: f64,
    /// The foot's least time in the air, s.
    pub swing: f64,
    /// How far ahead of the front foot the rear one lands, m.
    pub beside: f64,
    /// How far the rear toes are pressed for the ground they have left, m.
    pub toes: f64,
    /// Getting up: how far ahead of the centre of mass the foot steps, and how far inward of its hip, m.
    pub step: [f64; 2],
    /// Getting up, while the foot steps: how far past it the centre of mass is held, its height, m, and the pelvis's
    /// lean, rad.
    pub reaching: [f64; 3],
    /// Getting up: the centre of mass's height past which the hands let go, m.
    pub hands_off: f64,
}

/// A step up a face higher than a stair's.
const STEP: Tuning = Tuning {
    along: 8.82,
    up: 3.41,
    fastest: 11.2,
    over: 0.127,
    alone: 0.0377,
    inward: 0.0226,
    rise: [0.552, 1.08],
    height: 0.991,
    body: [8.7, 1.18],
    pelvis: [9.65, 1.09],
    lean: [0.608, 1.11],
    trunk: 0.069,
    legs: [0.297, 0.355],
    lever: 0.1,
    inside: 0.114,
    heed: 2.9,
    press: 72.2,
    lifts: 0.0108,
    swing: 0.658,
    beside: -0.0656,
    toes: 0.05,
    step: [0.0, 0.0],
    reaching: [0.0, 0.0, 0.0],
    hands_off: 0.0,
};

/// Getting up from hands and feet, or hands and knees.
const UP: Tuning = Tuning {
    along: 8.58,
    up: 6.21,
    fastest: 9.82,
    over: 0.0499,
    alone: 0.0265,
    inward: 0.0,
    rise: [0.22, 0.798],
    height: 0.96,
    body: [7.04, 0.744],
    pelvis: [8.92, 1.43],
    lean: [0.761, 1.77],
    trunk: 0.0435,
    legs: [0.0828, 0.371],
    lever: 0.615,
    inside: 0.05,
    heed: 2.33,
    press: 42.8,
    lifts: 0.0603,
    swing: 0.257,
    beside: -0.1,
    toes: 0.05,
    step: [-0.204, -0.0592],
    reaching: [0.155, 0.672, 1.59],
    hands_off: 0.709,
};

impl Kind {
    /// This kind's numbers.
    #[must_use]
    pub fn tuning(self) -> &'static Tuning {
        match self {
            Self::Step => &STEP,
            Self::Up => &UP,
        }
    }
}
