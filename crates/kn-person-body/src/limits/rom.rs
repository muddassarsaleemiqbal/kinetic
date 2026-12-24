//! Ranges of motion and peak torques by joint (`person-body-balance.md` §1.4's table).

use kn_units::{NewtonMeters, Radians};

use crate::anthro::Build;
use crate::skeleton::Joint;

/// A joint's range of motion: flexion (positive) and extension, abduction and adduction, and twist, each the lowest
/// and highest angle. A hinge uses its flexion range alone.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Range {
    /// Flexion: about the medio-lateral axis.
    pub flexion: [Radians; 2],
    /// Abduction: about the antero-posterior axis.
    pub abduction: [Radians; 2],
    /// Twist: about the segment's long axis.
    pub twist: [Radians; 2],
}

/// A joint's peak isometric torques.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Strength {
    /// Into flexion.
    pub flexion: NewtonMeters,
    /// Into extension.
    pub extension: NewtonMeters,
    /// About the other two axes (abduction and twist).
    pub lateral: NewtonMeters,
}

const fn deg(d: f64) -> Radians {
    Radians::new(d * (core::f64::consts::PI / 180.0))
}

const fn rg(flexion: [f64; 2], abduction: [f64; 2], twist: [f64; 2]) -> Range {
    Range {
        flexion: [deg(flexion[0]), deg(flexion[1])],
        abduction: [deg(abduction[0]), deg(abduction[1])],
        twist: [deg(twist[0]), deg(twist[1])],
    }
}

/// The range of motion of `joint`.
#[must_use]
pub const fn range(joint: Joint) -> Range {
    match joint {
        Joint::Lumbar => rg([-30.0, 70.0], [-30.0, 30.0], [-35.0, 35.0]),
        Joint::Neck => rg([-50.0, 60.0], [-40.0, 40.0], [-75.0, 75.0]),
        Joint::ShoulderLeft | Joint::ShoulderRight => rg([-50.0, 170.0], [-20.0, 170.0], [-70.0, 90.0]),
        Joint::ElbowLeft | Joint::ElbowRight => rg([0.0, 145.0], [0.0, 0.0], [0.0, 0.0]),
        Joint::WristLeft | Joint::WristRight => rg([-70.0, 75.0], [-25.0, 35.0], [-80.0, 80.0]),
        Joint::HipLeft | Joint::HipRight => rg([-25.0, 125.0], [-20.0, 45.0], [-40.0, 45.0]),
        Joint::KneeLeft | Joint::KneeRight => rg([0.0, 140.0], [0.0, 0.0], [0.0, 0.0]),
        Joint::AnkleLeft | Joint::AnkleRight => rg([-45.0, 25.0], [-22.0, 22.0], [-10.0, 10.0]),
    }
}

const fn st(flexion: f64, extension: f64, lateral: f64) -> Strength {
    Strength {
        flexion: NewtonMeters::new(flexion),
        extension: NewtonMeters::new(extension),
        lateral: NewtonMeters::new(lateral),
    }
}

/// The peak isometric torques of `joint` for someone of `build`: [`strength`]'s, which are the reference build's, by their
/// mass. A muscle's force goes with its cross-section, mass^⅔, and its lever with a length, mass^⅓ (Jaric, *Sports Med.* 32,
/// 2002; `docs/decisions.md` §1309).
#[must_use]
pub fn strength_of(joint: Joint, build: Build) -> Strength {
    let share = build.mass().value() / Build::REFERENCE.mass().value();
    let s = strength(joint);
    Strength { flexion: s.flexion * share, extension: s.extension * share, lateral: s.lateral * share }
}

/// The peak isometric torques of `joint` for the reference build. Where §1.4 gives one figure it holds every way; the ankle's plantar
/// flexion (140 N·m) is its extension, its dorsiflexion (60 N·m) its flexion, and its lateral strength the smaller,
/// 60 N·m (`docs/decisions.md` §339).
#[must_use]
pub const fn strength(joint: Joint) -> Strength {
    match joint {
        Joint::Lumbar => st(160.0, 220.0, 120.0),
        Joint::Neck => st(35.0, 35.0, 35.0),
        Joint::ShoulderLeft | Joint::ShoulderRight => st(95.0, 95.0, 95.0),
        Joint::ElbowLeft | Joint::ElbowRight => st(70.0, 70.0, 70.0),
        Joint::WristLeft | Joint::WristRight => st(22.0, 22.0, 22.0),
        Joint::HipLeft | Joint::HipRight => st(170.0, 240.0, 140.0),
        Joint::KneeLeft | Joint::KneeRight => st(110.0, 210.0, 110.0),
        Joint::AnkleLeft | Joint::AnkleRight => st(60.0, 140.0, 60.0),
    }
}
