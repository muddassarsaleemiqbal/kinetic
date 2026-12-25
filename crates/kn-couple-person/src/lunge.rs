//! The body carried over one foot and up onto it (`docs/decisions.md` §539).
//!
//! Three movements end the same way: the foot ahead stands flat with its knee deep, the other foot is behind on its toes,
//! and the body has to come up over the front foot before the rear one can leave the ground. They are a step up a face
//! higher than a stair's (a truck's 380 mm step), the rise from hands and feet once a foot has stepped up under the
//! chest, and the landing of a long step out of a deep lean (§583). A standing step's shift of the weight from
//! foot to foot is the same on level ground (§582). The walk's law, a pendulum over one straight leg, can do neither: the weight must pass between two feet at
//! different heights, both knees working.
//!
//! - **The push.** Each step the body is asked for a force and a moment: the force that brings its centre of mass along
//!   a reference path (a critically damped spring's, up and over the front foot) and the moment that turns the pelvis
//!   to its lean. [`share`](kn_person_balance::lipm::share) gives it as forces at the corners of the soles, and at the
//!   hands while they bear, each inside its friction cone ([`push`]).
//! - **The joints.** Those forces are fed forward to the joints as their static torques ([`crate::statics`]) and the
//!   ankles', clamped to a person's strength as every drive is; the legs' own springs, soft, only keep the knees where
//!   the path asks (Pratt et al., "Virtual model control", *Int. J. Robot. Res.* 20, 2001; Kuindersma et al., *Auton.
//!   Robots* 40, 2016: forces planned at the contacts, turned to torques through the legs) ([`limbs`]).
//! - **The phases.** [`Phase::Reach`]: on hands and rear toes, the front foot steps up under the body. [`Phase::Both`]:
//!   the weight passes to the front foot, the rear heel rising as its leg runs out. [`Phase::Alone`]: once the capture
//!   point stands over the front foot, the rear foot comes up beside it while the front leg straightens.
//!   [`Phase::Beside`]: both feet carry the rest of the rise, and the standing law takes over ([`phase`], [`place`]).
//! - **The numbers.** Each kind's gains, leans and times ([`tuning`]) were searched for in the world itself, by
//!   covariance matrix adaptation (Hansen & Ostermeier, *Evol. Comput.* 9, 2001) over several starts at once; none
//!   adds strength or a force from outside the body.

mod carry;
mod limbs;
mod phase;
mod place;
mod push;
mod start;
pub mod tuning;

use kn_math::DVec3;
use kn_person_motion::gait::SwingPath;

/// What a lunge came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Kind {
    /// The front foot landed on a face higher than a stair's.
    Step,
    /// Getting up from hands and feet.
    Up,
    /// The same on a slope ([`crate::slope`]).
    UpSlope,
    /// The same on a floor that holds the boots and palms poorly (§967).
    UpSlick,
    /// The front foot landed a long step out of a deep lean.
    Catch,
    /// The same out of the deepest leans, the body lower and faster.
    CatchFar,
    /// A standing step: the front foot stays and the other goes to a place near by ([`crate::walk`]).
    Shift,
    /// The same on ice, no harder on the ground than it holds (§966).
    Careful,
}

impl Kind {
    /// Whether it is a standing step.
    #[must_use]
    pub const fn is_standing_step(self) -> bool {
        matches!(self, Self::Shift | Self::Careful)
    }

    /// Whether it goes by the plane of the ground the body lay on, and its foot by where the body goes ([`crate::slope`]).
    #[must_use]
    pub const fn goes_by_the_ground(self) -> bool {
        matches!(self, Self::UpSlope | Self::UpSlick)
    }
}

/// Where a lunge stands.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) enum Phase {
    /// On the hands and the rear toes, the front foot this long on its way, s.
    Reach(f64),
    /// On both feet, the weight passing to the front one.
    Both,
    /// On the front foot, the rear one this long on its way beside it, s.
    Alone(f64),
    /// On both feet side by side, coming up straight.
    Beside,
}

/// A lunge under way.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Lunge {
    pub(crate) kind: Kind,
    pub(crate) phase: Phase,
    /// The foot ahead: 0 left, 1 right.
    pub(crate) front: usize,
    /// The front ankle where it stands, or will.
    pub(crate) foot: DVec3,
    /// The centre of mass as the weight began to pass.
    pub(crate) from: DVec3,
    /// The reference's place, and its velocity over the ground.
    pub(crate) at: DVec3,
    pub(crate) going: DVec3,
    /// The pelvis's lean asked, forward, rad.
    pub(crate) lean: f64,
    /// The way of the foot in the air: the front one's while it reaches, then the rear one's.
    pub(crate) path: Option<SwingPath>,
    /// The wrists as planted, left then right, while they bear.
    pub(crate) wrists: [Option<DVec3>; 2],
    /// A standing step's place for the ankle of the foot that goes, world, or in a rise the foot's first place while it steps.
    pub(crate) place: Option<DVec3>,
    /// The rear ankle as the weight began to pass.
    #[serde(default)]
    pub(crate) rear: DVec3,
    /// Seconds in the phase [`Phase::Both`].
    pub(crate) t: f64,
    /// Seconds in the phase [`Phase::Beside`].
    pub(crate) stood: f64,
}
