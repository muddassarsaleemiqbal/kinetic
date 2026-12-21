//! The camera's inputs, settings and output.

use kn_math::{DQuat, DVec3};
use kn_person::Look;

use crate::vor::Tilt;

/// Where the person's balance stands, as the camera needs it (`kn_person::balance::fall::State`, folded).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Fall {
    /// On the feet or seated: the eye on the plan.
    #[default]
    Upright,
    /// Falling, landing or lying: the view decoupled from the skull.
    Falling,
    /// Getting up: still decoupled.
    GettingUp,
}

/// One frame of the person as the camera reads it, never written back.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Frame {
    /// The eye on the balance controller's planned path: the planned centre of mass carried to the eye, with the
    /// planned crouch, step-up, rung, seat travel and the cab's planned attitude. Smooth by construction, known
    /// without delay: the low band.
    pub plan_eye: DVec3,
    /// The solved eye midpoint on the head.
    pub head_eye: DVec3,
    /// The solved head's roll and pitch in the world.
    pub head_tilt: Tilt,
    /// The support's slow attitude: level on foot, the cab's as planned when seated.
    pub reference: Tilt,
    /// Where the person looks (the mouse, 1:1).
    pub look: Look,
    /// The fall machine's state.
    pub fall: Fall,
    /// Sprinting: the vertical bob's clamp is 28 mm instead of 18.
    pub sprinting: bool,
    /// The precision-inspect zoom is held.
    pub inspect: bool,
    /// Seated: the seat's (or engine mount's) high-band displacement under the person, for the cab's micro-tremor.
    pub tremor: DVec3,
    /// The nearest point of the cab's interior (a pillar, a visor, a roll-cage bar) to the eye, when one is near.
    pub nearest: Option<DVec3>,
}

/// The player's comfort settings (§2.1; Accessibility).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    /// The head-motion scale, 0 to 1: how much of the head's own motion shows.
    pub bob_scale: f64,
    /// Horizon Lock: no disturbance roll or pitch at all, and the horizon held level.
    pub horizon_lock: bool,
    /// The horizontal field of view, degrees, 65 to 105.
    pub fov: f64,
}

impl Default for Settings {
    /// The defaults: scale 0.18, no lock, 80°.
    fn default() -> Self {
        Self { bob_scale: 0.18, horizon_lock: false, fov: 80.0 }
    }
}

/// What the renderer draws from: the eye, the view's yaw, pitch and roll, the field of view and the near plane.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct View {
    /// The eye's position, world.
    pub eye: DVec3,
    /// Yaw about +y from +x, radians.
    pub yaw: f64,
    /// Pitch up, radians.
    pub pitch: f64,
    /// Roll, right side down positive, radians.
    pub roll: f64,
    /// The horizontal field of view, degrees.
    pub fov: f64,
    /// The near plane, m.
    pub near: f64,
}

impl View {
    /// The view's rotation taking the camera's own axes (looking along −z, up +y, right +x, as the renderer's
    /// convention) to the world's: yaw about +y, then pitch, then roll about the view axis.
    #[must_use]
    pub fn rotation(&self) -> DQuat {
        // The renderer's camera looks along −z; the person's yaw 0 looks along +x, so turn −90° first.
        DQuat::from_rotation_y(-self.yaw - core::f64::consts::FRAC_PI_2)
            * DQuat::from_rotation_x(self.pitch)
            * DQuat::from_rotation_z(-self.roll)
    }
}
