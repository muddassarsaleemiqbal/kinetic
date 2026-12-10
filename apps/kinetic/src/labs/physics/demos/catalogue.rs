//! The list of demos, their keys and labels, and making one.

use bevy::prelude::KeyCode;
use kn_math::DVec3;

use super::{loose, structures, train};
use crate::labs::physics::sim::Lab;

/// A demo in the spawn menu.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(in crate::labs::physics) enum Demo {
    Boxes,
    Spheres,
    Stack,
    Chain,
    Bridge,
    Door,
    Pendulum,
    Boom,
    Break,
    Gears,
    Thousand,
    TenThousand,
}

impl Demo {
    /// Every demo, in menu order.
    pub(in crate::labs::physics) const ALL: [Self; 12] = [
        Self::Boxes,
        Self::Spheres,
        Self::Stack,
        Self::Chain,
        Self::Bridge,
        Self::Door,
        Self::Pendulum,
        Self::Boom,
        Self::Break,
        Self::Gears,
        Self::Thousand,
        Self::TenThousand,
    ];

    /// The menu's words for it.
    pub(in crate::labs::physics) fn label(self) -> &'static str {
        match self {
            Self::Boxes => "Boxes",
            Self::Spheres => "Spheres",
            Self::Stack => "Stack",
            Self::Chain => "50-link chain",
            Self::Bridge => "Rope bridge",
            Self::Door => "Hinged door",
            Self::Pendulum => "Pendulum",
            Self::Boom => "Loaded boom",
            Self::Break => "Break demo",
            Self::Gears => "Gear train",
            Self::Thousand => "1,000 boxes",
            Self::TenThousand => "10,000 boxes",
        }
    }

    /// Its key.
    pub(in crate::labs::physics) fn key(self) -> KeyCode {
        match self {
            Self::Boxes => KeyCode::Digit1,
            Self::Spheres => KeyCode::Digit2,
            Self::Stack => KeyCode::Digit3,
            Self::Chain => KeyCode::Digit4,
            Self::Bridge => KeyCode::Digit5,
            Self::Door => KeyCode::Digit6,
            Self::Pendulum => KeyCode::Digit7,
            Self::Boom => KeyCode::Digit8,
            Self::Break => KeyCode::Digit9,
            Self::Gears => KeyCode::Digit0,
            Self::Thousand => KeyCode::KeyB,
            Self::TenThousand => KeyCode::KeyN,
        }
    }

    /// Its key as printed on the keyboard.
    pub(in crate::labs::physics) fn key_name(self) -> &'static str {
        match self {
            Self::Boxes => "1",
            Self::Spheres => "2",
            Self::Stack => "3",
            Self::Chain => "4",
            Self::Bridge => "5",
            Self::Door => "6",
            Self::Pendulum => "7",
            Self::Boom => "8",
            Self::Break => "9",
            Self::Gears => "0",
            Self::Thousand => "B",
            Self::TenThousand => "N",
        }
    }
}

/// Makes a demo standing on the ground at `at`.
pub(in crate::labs::physics) fn spawn(lab: &mut Lab, demo: Demo, at: DVec3) {
    lab.spawned();
    match demo {
        Demo::Boxes => loose::boxes(lab, at),
        Demo::Spheres => loose::spheres(lab, at),
        Demo::Stack => loose::stack(lab, at),
        Demo::Chain => loose::chain(lab, at),
        Demo::Thousand => loose::thousand(lab, at),
        Demo::TenThousand => loose::ten_thousand(lab, at),
        Demo::Bridge => structures::bridge(lab, at),
        Demo::Door => structures::door(lab, at),
        Demo::Pendulum => structures::pendulum(lab, at),
        Demo::Boom => structures::boom(lab, at),
        Demo::Break => structures::breaking(lab, at),
        Demo::Gears => train::gear_train(lab, at),
    }
}
