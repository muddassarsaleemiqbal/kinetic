//! What the machine's builders record: each actuator, its joint and its size.

use kn_physics::JointId;

/// An actuator's kind and size.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Drive {
    /// A cylinder on a slider: bore, rod diameter and stroke, m.
    Cylinder {
        /// Bore.
        bore: f64,
        /// Rod diameter.
        rod: f64,
        /// Stroke.
        stroke: f64,
    },
    /// A hydraulic motor on a hinge: displacement, cc/rev.
    Motor {
        /// Displacement.
        cc: f64,
    },
}

/// An actuator: its joint, its drive, and how far its hoses run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Act {
    /// The joint it drives.
    pub(crate) joint: JointId,
    /// What drives it.
    pub(crate) drive: Drive,
    /// Its hoses' length, m.
    pub(crate) hose: f64,
}

impl Act {
    /// A cylinder.
    pub(crate) fn cylinder(joint: JointId, bore: f64, rod: f64, stroke: f64, hose: f64) -> Self {
        Self { joint, drive: Drive::Cylinder { bore, rod, stroke }, hose }
    }

    /// A motor.
    pub(crate) fn motor(joint: JointId, cc: f64, hose: f64) -> Self {
        Self { joint, drive: Drive::Motor { cc }, hose }
    }
}
