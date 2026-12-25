//! Each joint drive's stiffness, damping and torque caps.
//!
//! A drive is a spring and a damper on the joint's error from its target, implicit, so it is stable at any
//! stiffness, and clamped to the joint's peak isometric torques (§1.4), so the person can never push harder than a
//! person can. Its stiffness gives the load it moves a natural frequency of 2.5 Hz at critical damping. The load is
//! what the joint holds up standing: for a leg joint the whole body above it, for the trunk, neck and arms the part
//! beyond it, as inertia about the joint. The ankles are set apart: together they hold the body as an inverted pendulum
//! at twice gravity's negative stiffness, critically damped, and what they may push is bounded by what the soles can
//! carry ([`crate::hold::Posture::soles`]).

use kn_math::{DVec3, det};
use kn_person_body::limits::strength_of;
use kn_person_body::{Joint, Layout};

use crate::statics::beyond;

/// The drives' natural frequency, rad/s: 2.5 Hz (estimate, `docs/decisions.md` §345).
const FREQUENCY: f64 = 2.5 * core::f64::consts::TAU;
/// A swinging leg's drives' natural frequency on the leg alone, rad/s: 6 Hz (estimate, `docs/decisions.md` §361),
/// so a 0.2 s swing is tracked; the hip's torque cap bounds it well before this matters.
const SWING_FREQUENCY: f64 = 6.0 * core::f64::consts::TAU;

/// One joint's drive.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Gain {
    /// N·m/rad.
    pub stiffness: f64,
    /// N·m·s/rad.
    pub damping: f64,
    /// The torque caps, N·m: flexion, extension, and either way sideways and in twist.
    pub flexion: f64,
    /// See `flexion`.
    pub extension: f64,
    /// See `flexion`.
    pub lateral: f64,
}

impl Gain {
    /// `joint`'s drive for `layout`.
    #[must_use]
    pub fn of(layout: &Layout, joint: Joint) -> Self {
        let i = load_inertia(layout, joint);
        let s = strength_of(joint, layout.build);
        let (stiffness, damping) = if matches!(joint, Joint::AnkleLeft | Joint::AnkleRight) {
            // Both ankles hold the whole body as an inverted pendulum whose gravity is a negative stiffness `m g z`:
            // each takes half of three times it, so together they leave twice gravity's, critically damped.
            let gravity = gravity_stiffness(layout, joint);
            (1.5 * gravity, det::sqrt(2.0 * gravity * i))
        } else {
            (FREQUENCY * FREQUENCY * i, 2.0 * FREQUENCY * i)
        };
        Self {
            stiffness,
            damping,
            flexion: s.flexion.value(),
            extension: s.extension.value(),
            lateral: s.lateral.value(),
        }
    }

    /// `joint`'s drive while its leg swings free: the load is the leg beyond the joint, not the body above it,
    /// critically damped at [`SWING_FREQUENCY`]. Joints off the legs keep [`Gain::of`].
    #[must_use]
    pub fn swinging(layout: &Layout, joint: Joint) -> Self {
        let standing = Self::of(layout, joint);
        if !is_leg(joint) {
            return standing;
        }
        let anchor = layout.joint(joint).map_or(DVec3::ZERO, |p| p.anchor);
        let i: f64 = layout.segments.iter().filter(|s| beyond(s.segment, joint)).map(|s| own_inertia(s, anchor)).sum();
        let w = SWING_FREQUENCY;
        Self { stiffness: w * w * i, damping: 2.0 * w * i, ..standing }
    }

    /// `joint`'s drive while a hand bears the body, as on a ladder's rung: an arm joint's load is the rest of the body
    /// beyond its hand, the lumbar's the whole body, at the standing drives' frequency (a hanging arm's muscles set
    /// to the load they carry, as a stance leg's are). Other joints keep [`Gain::of`]; the torque caps are the joint's
    /// own.
    #[must_use]
    pub fn bearing(layout: &Layout, joint: Joint) -> Self {
        let standing = Self::of(layout, joint);
        let arm = is_arm(joint);
        if !arm && joint != Joint::Lumbar {
            return standing;
        }
        let anchor = layout.joint(joint).map_or(DVec3::ZERO, |p| p.anchor);
        let i: f64 =
            layout.segments.iter().filter(|s| !arm || !beyond(s.segment, joint)).map(|s| own_inertia(s, anchor)).sum();
        let w = FREQUENCY;
        Self { stiffness: w * w * i, damping: 2.0 * w * i, ..standing }
    }

    /// The least and greatest torque on drive axis `k` (0 flexion, 1 abduction, 2 twist).
    #[must_use]
    pub fn caps(&self, k: usize) -> (f64, f64) {
        if k == 0 { (-self.extension, self.flexion) } else { (-self.lateral, self.lateral) }
    }

    /// The same drive with `share` of its strength.
    #[must_use]
    pub(crate) fn held_at(self, share: f64) -> Self {
        let [flexion, extension, lateral] = [self.flexion, self.extension, self.lateral].map(|most| most * share);
        Self { flexion, extension, lateral, ..self }
    }

    /// The same drive with its stiffness and damping scaled by `share` (a braced fall's).
    #[must_use]
    pub fn scaled(&self, share: f64, damping_ratio: f64) -> Self {
        if share == 1.0 && damping_ratio == 1.0 {
            return *self;
        }
        let k = self.stiffness * share;
        // ζ against the same load: c = 2 ζ √(k I), I = k₀ / ω².
        let load = self.stiffness / (FREQUENCY * FREQUENCY);
        Self { stiffness: k, damping: 2.0 * damping_ratio * det::sqrt(k * load), ..*self }
    }
}

/// Gravity's negative stiffness about `joint` on what it holds up standing, `Σ m g (y − y_joint)`, N·m/rad.
fn gravity_stiffness(layout: &Layout, joint: Joint) -> f64 {
    let anchor = layout.joint(joint).map_or(DVec3::ZERO, |p| p.anchor);
    layout
        .segments
        .iter()
        .filter(|s| !beyond(s.segment, joint))
        .map(|s| s.mass.value() * kn_person_balance::lipm::G * (s.centre.y - anchor.y))
        .sum()
}

/// The inertia about `joint` of what it holds up standing, kg·m².
fn load_inertia(layout: &Layout, joint: Joint) -> f64 {
    let anchor = layout.joint(joint).map_or(DVec3::ZERO, |p| p.anchor);
    let leg = is_leg(joint);
    layout.segments.iter().filter(|s| beyond(s.segment, joint) != leg).map(|s| own_inertia(s, anchor)).sum()
}

/// A segment's inertia about `anchor`: its mass at its distance, plus its largest own moment, kg·m².
fn own_inertia(s: &kn_person_body::SegmentBody, anchor: DVec3) -> f64 {
    let r = s.centre - anchor;
    let [long, trans, sag] = s.inertia.map(|x| x.value());
    s.mass.value() * r.length_squared() + det::max(long, det::max(trans, sag))
}

/// Whether `joint` is a shoulder, elbow or wrist.
pub(crate) fn is_arm(joint: Joint) -> bool {
    matches!(
        joint,
        Joint::ShoulderLeft
            | Joint::ShoulderRight
            | Joint::ElbowLeft
            | Joint::ElbowRight
            | Joint::WristLeft
            | Joint::WristRight
    )
}

/// Whether `joint` is a hip, knee or ankle.
pub(crate) fn is_leg(joint: Joint) -> bool {
    matches!(
        joint,
        Joint::HipLeft | Joint::HipRight | Joint::KneeLeft | Joint::KneeRight | Joint::AnkleLeft | Joint::AnkleRight
    )
}
