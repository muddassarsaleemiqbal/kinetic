//! Each kind of lunge's gains, leans and times, as the search found them, to three figures (`docs/decisions.md` §539).

use kn_math::det;
use kn_person_body::Build;

use super::Kind;
use crate::rig::Person;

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
    /// How far toward the rear foot across the heading the body is brought on both feet, m.
    pub aside: f64,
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
    /// The centre of mass's least height when the rear foot lifts, over its quiet standing height.
    pub lifts_above: f64,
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
    /// Getting up on a slope: how much steeper than upright against the slope the push-up's limbs are set, over the slope.
    pub leans: f64,
    /// Getting up on a slope, how the foot follows the body as it steps ([`crate::slope`]): the shares of the way the capture
    /// point stands off its place across the heading and along it, how far past the foot it is wanted, m, and the share
    /// of the time left that it is led by.
    pub follows: [f64; 4],
}

/// A step up a face higher than a stair's.
const STEP: Tuning = Tuning {
    along: 8.82,
    up: 3.41,
    fastest: 11.2,
    over: 0.127,
    aside: 0.0,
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
    lifts_above: 0.0,
    swing: 0.658,
    beside: -0.0656,
    toes: 0.05,
    step: [0.0, 0.0],
    reaching: [0.0, 0.0, 0.0],
    hands_off: 0.0,
    leans: 0.0,
    follows: [0.0; 4],
};

/// Getting up from hands and feet, or hands and knees.
const UP: Tuning = Tuning {
    along: 7.96,
    up: 6.41,
    fastest: 10.8,
    over: 0.0547,
    aside: -0.00365,
    alone: 0.0269,
    inward: 0.00561,
    rise: [0.214, 0.888],
    height: 0.964,
    body: [7.74, 0.599],
    pelvis: [9.6, 1.82],
    // How fast it changes, by trials (§956): at the search's 2.24 the trunk came upright past its height and one in twelve fell back.
    lean: [0.877, 1.24],
    trunk: -0.0181,
    legs: [0.0899, 0.281],
    lever: 0.602,
    inside: 0.0414,
    heed: 2.33,
    press: 61.8,
    lifts: 0.072,
    lifts_above: 0.142,
    swing: 0.258,
    beside: -0.113,
    toes: 0.0171,
    step: [-0.188, 0.0927],
    reaching: [0.16, 0.673, 1.68],
    hands_off: 0.695,
    leans: 0.0,
    follows: [0.0; 4],
};

/// The same on a slope, searched for on slopes of 3 to 22 % (§1308).
const UP_SLOPE: Tuning = Tuning {
    along: 9.09,
    up: 7.11,
    fastest: 11.0,
    over: 0.0501,
    aside: 0.014,
    alone: 0.0234,
    inward: 0.0262,
    rise: [0.072, 0.839],
    height: 0.964,
    body: [9.38, 0.485],
    pelvis: [8.09, 1.49],
    lean: [0.868, 1.44],
    trunk: -0.0181,
    legs: [0.03, 0.278],
    lever: 0.447,
    inside: 0.0715,
    heed: 2.25,
    press: 62.0,
    lifts: 0.0384,
    lifts_above: 0.14,
    swing: 0.24,
    beside: -0.111,
    toes: 0.0171,
    step: [-0.25, 0.102],
    reaching: [0.146, 0.627, 1.74],
    hands_off: 0.637,
    leans: 0.0469,
    follows: [0.792, 0.485, -0.0143, -0.139],
};

/// The same on a floor that holds the boots by 0.1 to 0.25, searched for there (§967).
const UP_SLICK: Tuning = Tuning {
    along: 6.43,
    up: 8.72,
    fastest: 6.9,
    over: 0.0734,
    aside: 0.0245,
    alone: 0.0887,
    inward: -0.0225,
    rise: [0.197, 0.789],
    height: 0.96,
    body: [8.5, 0.416],
    pelvis: [8.61, 1.19],
    lean: [0.589, 0.867],
    trunk: 0.243,
    legs: [0.197, 0.518],
    lever: 0.573,
    inside: 0.1,
    heed: 2.38,
    press: 33.9,
    lifts: -0.036,
    lifts_above: 0.0719,
    swing: 0.204,
    beside: -0.0674,
    toes: 0.0597,
    step: [0.0714, 0.0656],
    reaching: [0.0603, 0.691, 1.53],
    hands_off: 0.641,
    leans: 0.0783,
    follows: [0.959, 0.658, 0.0106, 0.00177],
};

/// Landing a long step out of a deep lean.
const CATCH: Tuning = Tuning {
    along: 2.62,
    up: 7.67,
    fastest: 12.9,
    over: 0.0294,
    aside: 0.0,
    alone: 0.0517,
    inward: 0.0,
    rise: [0.297, 0.635],
    height: 0.934,
    body: [2.83, 0.625],
    pelvis: [5.98, 0.545],
    lean: [0.275, 4.7],
    trunk: -0.133,
    legs: [0.645, 0.66],
    lever: 0.63,
    inside: 0.05,
    heed: 4.88,
    press: 58.0,
    lifts: -0.0512,
    lifts_above: 0.797,
    swing: 0.311,
    beside: -0.1,
    toes: 0.13,
    step: [0.0, 0.0],
    reaching: [0.0, 0.0, 0.0],
    hands_off: 0.0,
    leans: 0.0,
    follows: [0.0; 4],
};

/// Landing the longest steps, out of the deepest leans.
const CATCH_FAR: Tuning = Tuning {
    along: 2.0,
    up: 6.55,
    fastest: 11.4,
    over: -0.0255,
    aside: 0.0,
    alone: -0.00356,
    inward: 0.0,
    rise: [0.277, 0.835],
    height: 0.944,
    body: [2.0, 0.773],
    pelvis: [5.87, 0.682],
    lean: [0.0592, 5.03],
    trunk: 0.0234,
    legs: [0.684, 0.859],
    lever: 0.453,
    inside: 0.05,
    heed: 4.56,
    press: 40.0,
    lifts: -0.1,
    lifts_above: 0.788,
    swing: 0.374,
    beside: -0.0879,
    toes: 0.15,
    step: [0.0, 0.0],
    reaching: [0.0, 0.0, 0.0],
    hands_off: 0.0,
    leans: 0.0,
    follows: [0.0; 4],
};

/// A standing step.
const SHIFT: Tuning = Tuning {
    along: 6.6,
    up: 4.18,
    fastest: 5.3,
    over: 0.0562,
    aside: 0.0562,
    alone: 0.0684,
    inward: 0.0414,
    rise: [0.0, 1.0],
    height: 0.975,
    body: [6.09, 1.17],
    pelvis: [12.0, 0.92],
    lean: [0.0, 1.0],
    trunk: 0.0,
    legs: [0.631, 0.712],
    lever: 0.338,
    inside: 0.0887,
    heed: 1.0,
    press: 21.0,
    lifts: 0.0103,
    lifts_above: 0.0,
    swing: 0.374,
    beside: 0.0,
    toes: 0.0111,
    step: [0.0, 0.0],
    reaching: [0.0, 0.0, 0.0],
    hands_off: 0.0,
    leans: 0.0,
    follows: [0.0; 4],
};

/// A standing step on ice.
const CAREFUL: Tuning = Tuning {
    along: 7.21,
    up: 3.94,
    fastest: 6.42,
    over: 0.0701,
    aside: 0.041,
    alone: 0.0831,
    inward: 0.0465,
    height: 0.982,
    body: [9.16, 1.27],
    pelvis: [13.8, 0.954],
    legs: [0.2, 0.385],
    lever: 0.136,
    inside: 0.0853,
    heed: 1.72,
    press: 5.96,
    lifts: 0.074,
    swing: 0.312,
    toes: 0.0241,
    ..SHIFT
};

impl Tuning {
    /// The same for someone `tall` times as tall as whom it was found for, by dynamic similarity: lengths go with the height and times
    /// with its root (§1505).
    #[must_use]
    pub fn for_height(&self, tall: f64) -> Self {
        let slow = det::sqrt(tall);
        let spring = |[frequency, ratio]: [f64; 2]| [frequency / slow, ratio];
        let [ahead, high, lean] = self.reaching;
        let [leaned, rate] = self.lean;
        Self {
            along: self.along / slow,
            up: self.up / slow,
            over: self.over * tall,
            aside: self.aside * tall,
            alone: self.alone * tall,
            inward: self.inward * tall,
            body: spring(self.body),
            pelvis: spring(self.pelvis),
            lean: [leaned, rate / slow],
            lever: self.lever * tall,
            inside: self.inside * tall,
            lifts: self.lifts * tall,
            swing: self.swing * slow,
            beside: self.beside * tall,
            toes: self.toes * tall,
            step: self.step.map(|way| way * tall),
            reaching: [ahead * tall, high * tall, lean],
            hands_off: self.hands_off * tall,
            ..*self
        }
    }
}

impl Kind {
    /// This kind's numbers.
    #[must_use]
    pub fn tuning(self) -> &'static Tuning {
        match self {
            Self::Step => &STEP,
            Self::Up => &UP,
            Self::UpSlope => &UP_SLOPE,
            Self::UpSlick => &UP_SLICK,
            Self::Catch => &CATCH,
            Self::CatchFar => &CATCH_FAR,
            Self::Shift => &SHIFT,
            Self::Careful => &CAREFUL,
        }
    }
}

impl Person {
    /// `kind`'s numbers for this person's height.
    pub(crate) fn tuned(&self, kind: Kind) -> Tuning {
        kind.tuning().for_height(self.layout.build.stature() / Build::REFERENCE.stature())
    }
}
