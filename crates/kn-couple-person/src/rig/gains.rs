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
use kn_person_body::limits::strength;
use kn_person_body::{Joint, Layout};

use crate::statics::beyond;

/// The drives' natural frequency, rad/s: 2.5 Hz (estimate, `docs/decisions.md` §345).
const FREQUENCY: f64 = 2.5 * core::f64::consts::TAU;

/// One joint's drive.
#[derive(Clone, Copy, Debug, PartialEq)]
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
        let s = strength(joint);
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

    /// The least and greatest torque on drive axis `k` (0 flexion, 1 abduction, 2 twist).
    #[must_use]
    pub fn caps(&self, k: usize) -> (f64, f64) {
        if k == 0 { (-self.extension, self.flexion) } else { (-self.lateral, self.lateral) }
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
    let leg = matches!(
        joint,
        Joint::HipLeft | Joint::HipRight | Joint::KneeLeft | Joint::KneeRight | Joint::AnkleLeft | Joint::AnkleRight
    );
    layout
        .segments
        .iter()
        .filter(|s| beyond(s.segment, joint) != leg)
        .map(|s| {
            let r = s.centre - anchor;
            let [long, trans, sag] = s.inertia.map(|x| x.value());
            s.mass.value() * r.length_squared() + det::max(long, det::max(trans, sag))
        })
        .sum()
}
