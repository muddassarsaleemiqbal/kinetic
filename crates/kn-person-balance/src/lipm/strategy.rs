//! The ankle and hip strategies, and the numbers a standing person balances with.
//!
//! - **Ankle:** the centre of pressure moves within the sole's functional range, 85 % of the way to the heel and 80 %
//!   of the way to the toe (estimates; with §1.2's boot they give the research's −0.047 to +0.170 m about the ankle,
//!   `prevalidate-person.md` §2.1).
//! - **Hip:** the trunk swung about the hips is a flywheel (Pratt et al. 2006, §5): a torque `τ` held for `t₁` and
//!   reversed for `t₁` moves the centroidal moment pivot `τ / (m g)` ahead and back, and extends the capturable
//!   region by `Δr = τ/(m g) · (1 − e^{−ω t₁})²`, with `t₁ = √(θ I / τ)` so the trunk stops at its limit `θ`. `I` is
//!   the upper body's own inertia plus its reduced mass against the legs times the square of its centre's height over
//!   the hips. §2.1's low end, 150 N·m and 40°, is the default.

use kn_math::det;
use kn_person_body::{Joint, Layout, Segment};
use kn_units::{Kilograms, Meters, NewtonMeters, Radians, Seconds};

use super::G;

/// The share of the heel's distance behind the ankle the centre of pressure reaches: estimate.
const HEEL_REACH: f64 = 0.85;
/// The share of the toe's distance ahead of the ankle it reaches: estimate.
const TOE_REACH: f64 = 0.80;
/// How far ahead of the ankles the centre of mass stands in quiet stance, over the stature: 4 cm at 1.755 m
/// (quiet stance's mean centre of pressure, a few centimetres ahead of the ankles: Winter, "Human balance and
/// posture control during standing and walking", *Gait & Posture* 3, 1995; estimate).
const QUIET_LEAD: f64 = 0.0228;
/// A recovery step's reaction, from the disturbance to the foot's lift-off: estimate (`docs/decisions.md` §341).
const REACTION: f64 = 0.10;
/// A recovery step's swing: estimate (§341).
const SWING: f64 = 0.20;
/// The longest recovery step, ankle to ankle, over the stature: estimate (§341).
const LONGEST_STEP: f64 = 0.49;

/// The centre of pressure's reach about the ankle, along the foot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FootRange {
    /// Behind the ankle, towards the heel.
    pub behind: Meters,
    /// Ahead of the ankle, towards the toe.
    pub ahead: Meters,
}

impl FootRange {
    /// The functional range of `layout`'s boot.
    #[must_use]
    pub fn of(layout: &Layout) -> Self {
        let (length, _) = layout.sole();
        let heel = layout.heel_behind_ankle();
        Self { behind: heel * HEEL_REACH, ahead: (length - heel) * TOE_REACH }
    }
}

/// A standing person's balance numbers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stance {
    /// The whole mass.
    pub mass: Kilograms,
    /// The centre of mass's height over the ground.
    pub height: Meters,
    /// The sole's centre-of-pressure reach.
    pub foot: FootRange,
    /// The boot sole's width.
    pub sole_width: Meters,
    /// How far ahead of the ankles the centre of mass stands quietly.
    pub lead: Meters,
    /// The hip strategy's torque.
    pub hip_torque: NewtonMeters,
    /// The trunk's swing limit.
    pub hip_angle: Radians,
    /// The upper body's effective inertia about the hips, kg·m².
    pub trunk_inertia: f64,
    /// A recovery step's reaction.
    pub reaction: Seconds,
    /// A recovery step's swing.
    pub swing: Seconds,
    /// The longest recovery step.
    pub longest_step: Meters,
}

impl Stance {
    /// `layout` standing with §2.1's default hip strategy (150 N·m, 40°).
    #[must_use]
    pub fn of(layout: &Layout) -> Self {
        let h = layout.build.stature().value();
        Self {
            mass: layout.mass(),
            height: Meters::new(layout.centre_of_mass().y),
            foot: FootRange::of(layout),
            sole_width: layout.sole().1,
            lead: Meters::new(QUIET_LEAD * h),
            hip_torque: NewtonMeters::new(150.0),
            hip_angle: Radians::new(40.0 * (core::f64::consts::PI / 180.0)),
            trunk_inertia: trunk_inertia(layout),
            reaction: Seconds::new(REACTION),
            swing: Seconds::new(SWING),
            longest_step: Meters::new(LONGEST_STEP * h),
        }
    }

    /// `ω` on level ground.
    #[must_use]
    pub fn omega(&self) -> f64 {
        super::omega(G, self.height.value())
    }

    /// The hip strategy's extension of the capturable region, m.
    #[must_use]
    pub fn hip_margin(&self) -> f64 {
        let (tau, m) = (self.hip_torque.value(), self.mass.value());
        if !(tau > 0.0 && m > 0.0) {
            return 0.0;
        }
        let t1 = det::sqrt(self.hip_angle.value() * self.trunk_inertia / tau);
        let grow = 1.0 - det::exp(-self.omega() * t1);
        tau / (m * G) * grow * grow
    }

    /// The largest sudden forward change of velocity recovered with the feet in place, ankle and hip together:
    /// `Δv = ω (toe reach − lead + Δr_hip)`, m/s.
    #[must_use]
    pub fn feet_in_place_limit(&self) -> f64 {
        self.omega() * (self.foot.ahead.value() - self.lead.value() + self.hip_margin())
    }
}

/// The upper body's (pelvis excluded) effective inertia for trunk rotation about the hips, kg·m².
fn trunk_inertia(layout: &Layout) -> f64 {
    let hip = layout.joint(Joint::HipLeft).map_or(0.0, |j| j.anchor.y);
    let upper = [
        Segment::Torso,
        Segment::HeadNeck,
        Segment::UpperArmLeft,
        Segment::UpperArmRight,
        Segment::ForearmLeft,
        Segment::ForearmRight,
        Segment::HandLeft,
        Segment::HandRight,
    ];
    let (mut m, mut moment, mut own) = (0.0, 0.0, 0.0);
    for s in upper.iter().filter_map(|s| layout.segment(*s)) {
        let mass = s.mass.value();
        m += mass;
        moment += mass * (s.centre.y - hip);
        let [_, _, sag] = s.inertia;
        own += sag.value();
    }
    if m <= 0.0 {
        return 0.0;
    }
    let d = moment / m;
    // Each segment's spread about the upper body's own centre.
    let spread: f64 = upper
        .iter()
        .filter_map(|s| layout.segment(*s))
        .map(|s| s.mass.value() * (s.centre.y - hip - d) * (s.centre.y - hip - d))
        .sum();
    let total = layout.mass().value();
    let reduced = m * (total - m) / total;
    own + spread + reduced * d * d
}
