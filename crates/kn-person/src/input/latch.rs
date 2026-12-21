//! The input latched each step, and the look it turns.

use core::f64::consts::FRAC_PI_2;

use kn_math::{DVec3, det};

/// The buttons held this step, as bits.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Buttons(pub u32);

impl Buttons {
    /// Sprint (`Shift`).
    pub const SPRINT: Self = Self(1);
    /// Crouch (`Ctrl` or `C`).
    pub const CROUCH: Self = Self(1 << 1);
    /// Jump or vault (`Space`).
    pub const JUMP: Self = Self(1 << 2);
    /// Interact with what is aimed at.
    pub const INTERACT: Self = Self(1 << 3);
    /// The primary mouse button: press, toggle, grab.
    pub const PRIMARY: Self = Self(1 << 4);
    /// The secondary mouse button: the precision-inspect zoom.
    pub const SECONDARY: Self = Self(1 << 5);
    /// Buckle or unbuckle the belt.
    pub const BELT: Self = Self(1 << 6);
    /// Change the camera.
    pub const CAMERA: Self = Self(1 << 7);

    /// Whether every bit of `other` is held.
    #[must_use]
    pub const fn holds(self, other: Self) -> bool {
        self.0 & other.0 == other.0
    }

    /// These buttons with `other`'s too.
    #[must_use]
    pub const fn with(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }
}

/// One 240 Hz step's input (§2.4): the movement keys as axes, the mouse's motion in radians (raw, 1:1, no
/// acceleration curve), the buttons, the wheel's notches and a drag on a control.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PersonInput {
    /// Strafe right and forward, each −1 to 1 (`D`/`A`, `W`/`S`).
    pub move_axes: [f64; 2],
    /// The mouse's motion this step, radians: right, then down.
    pub look_delta: [f64; 2],
    /// The buttons held.
    pub buttons: Buttons,
    /// The wheel's notches this step, up positive.
    pub wheel_delta: i16,
    /// A drag on an aimed control this step, its two screen axes.
    pub drag_delta: [f64; 2],
}

/// The most the look pitches up or down: 89°, short of straight up so the yaw stays defined.
const PITCH_LIMIT: f64 = FRAC_PI_2 - core::f64::consts::PI / 180.0;

/// Where the person looks: yaw about +y from +x (towards +z, the body's right, positive) and pitch up positive.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Look {
    /// The yaw, radians, wrapped into (−π, π].
    pub yaw: f64,
    /// The pitch, radians, within ±89°.
    pub pitch: f64,
}

impl Look {
    /// Turned by the step's mouse motion, 1:1: right turns right, down looks down.
    #[must_use]
    pub fn turned(self, input: &PersonInput) -> Self {
        let [dx, dy] = input.look_delta;
        let yaw = self.yaw + dx;
        Self {
            yaw: det::atan2(det::sin(yaw), det::cos(yaw)),
            pitch: det::clamp(self.pitch - dy, -PITCH_LIMIT, PITCH_LIMIT),
        }
    }

    /// The level forward direction.
    #[must_use]
    pub fn forward(self) -> DVec3 {
        let (s, c) = det::sin_cos(self.yaw);
        DVec3::new(c, 0.0, s)
    }

    /// The level direction to the right.
    #[must_use]
    pub fn right(self) -> DVec3 {
        let (s, c) = det::sin_cos(self.yaw);
        DVec3::new(-s, 0.0, c)
    }

    /// The direction looked along.
    #[must_use]
    pub fn gaze(self) -> DVec3 {
        let (sp, cp) = det::sin_cos(self.pitch);
        self.forward() * cp + DVec3::Y * sp
    }
}
