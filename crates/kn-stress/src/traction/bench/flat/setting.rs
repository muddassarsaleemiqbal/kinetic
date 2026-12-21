//! What the rig is set to: its tyre, its belt's ground and its sweep.

use kn_terrain_contact::ShearLocal;
use kn_terrain_soil::{Bekker, SoilKind, TABLE_2_3};
use kn_tyre::gas::Bead;
use kn_tyre::size::{Class, Designation, Generated};
use kn_tyre::thermal::GripWindow;
use kn_units::Meters;

/// The slip ratio a sweep reaches either way, and the slip angle, degrees.
const RATIO: f64 = 0.3;
const ANGLE: f64 = 12.0;
/// The slip angle a combined sweep holds, degrees.
const HELD: f64 = 6.0;
/// A sweep's whole round, s: to one end, to the other and back.
const ROUND: f64 = 12.0;

/// The tyre on the rig.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Specimen {
    /// A sedan's 205/55R16.
    #[default]
    Car,
    /// A truck's 385/65R22.5.
    Truck,
    /// A tractor's rear 650/65R38.
    Tractor,
}

impl Specimen {
    /// The next one round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Car => Self::Truck,
            Self::Truck => Self::Tractor,
            Self::Tractor => Self::Car,
        }
    }

    /// Its designation.
    #[must_use]
    pub const fn designation(self) -> &'static str {
        match self {
            Self::Car => "205/55R16 91V",
            Self::Truck => "385/65R22.5 160K",
            Self::Tractor => "650/65R38 157D",
        }
    }

    /// The tyre its designation gives.
    pub(super) fn tyre(self) -> Option<Generated> {
        Generated::from(&Designation::parse(self.designation())?, None)
    }
}

/// The bead a class's tyre has.
pub(super) const fn bead(class: Class) -> Bead {
    match class {
        Class::Truck | Class::EarthMover | Class::Aircraft => Bead::TRUCK,
        Class::Agricultural => Bead::AGRICULTURAL,
        Class::Passenger | Class::LightTruck => Bead::CAR,
    }
}

/// The compound a class's tyre is made of: its grip window and its abradability over the road tyre's.
pub(super) const fn compound(class: Class) -> (GripWindow, f64) {
    match class {
        Class::Passenger | Class::Aircraft => (GripWindow::SUMMER, 1.0),
        Class::LightTruck => (GripWindow::ALL_SEASON, 1.0),
        Class::Truck => (GripWindow::ALL_SEASON, 0.8),
        Class::Agricultural | Class::EarthMover => (GripWindow::OTR, 0.6),
    }
}

/// What the belt carries.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Ground {
    /// Dry asphalt.
    #[default]
    Dry,
    /// Asphalt under 2 mm of water.
    Wet,
    /// Dry asphalt with a 50 mm kerb, a metre wide, every four metres.
    Kerb,
    /// Wet heavy clay, 150 mm over a hard pan.
    Mud,
}

impl Ground {
    /// The next one round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Dry => Self::Wet,
            Self::Wet => Self::Kerb,
            Self::Kerb => Self::Mud,
            Self::Mud => Self::Dry,
        }
    }

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Dry => "dry asphalt",
            Self::Wet => "asphalt under 2 mm of water",
            Self::Kerb => "a 50 mm kerb at a walk",
            Self::Mud => "wet clay, 150 mm deep",
        }
    }

    /// The water standing on it.
    pub(super) const fn water(self) -> Meters {
        Meters::new(if matches!(self, Self::Wet) { 0.002 } else { 0.0 })
    }

    /// The fastest its belt runs, m/s: a walk over the kerb and 10 km/h in mud.
    pub(super) const fn fastest(self) -> f64 {
        match self {
            Self::Dry | Self::Wet => f64::INFINITY,
            Self::Kerb => 1.0,
            Self::Mud => 10.0 / 3.6,
        }
    }
}

/// The mud's depth over its hard pan, m.
pub(super) const PAN: Meters = Meters::new(0.15);

/// The mud: Wong's heavy clay (WES) at 40 % moisture (*Theory of Ground Vehicles*, 4th ed., 2008, Table 2.3), its shear
/// displacement modulus and residual strength the kind's (`kn_terrain_soil::SoilKind::Clay`).
pub(super) fn mud() -> Option<(Bekker, ShearLocal)> {
    let row = TABLE_2_3.iter().find(|r| r.name == "Heavy clay" && r.moisture == "40 %")?;
    let clay = SoilKind::Clay.params();
    let shear = ShearLocal {
        cohesion: row.cohesion,
        friction: row.friction,
        modulus: clay.shear_modulus,
        residual: clay.residual_ratio,
        adhesion: clay.adhesion,
    };
    Some((row.sinkage, shear))
}

/// How the slip is swept.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Sweep {
    /// The slip angle, 12° either way.
    #[default]
    Angle,
    /// The slip ratio, 0.3 either way: braked, then driven.
    Ratio,
    /// The slip ratio with 6° of slip angle held: along the friction ellipse.
    Combined,
    /// None: the wheel rolls free and straight.
    Free,
}

impl Sweep {
    /// The next one round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Angle => Self::Ratio,
            Self::Ratio => Self::Combined,
            Self::Combined => Self::Free,
            Self::Free => Self::Angle,
        }
    }

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Angle => "slip angle",
            Self::Ratio => "slip ratio",
            Self::Combined => "slip ratio at 6° of slip angle",
            Self::Free => "rolling free",
        }
    }

    /// The slip ratio and the slip angle, rad, `time` seconds into it: a triangle from nought to one end, to the other
    /// and back.
    #[must_use]
    pub fn at(self, time: f64) -> (f64, f64) {
        let t = (time / ROUND).rem_euclid(1.0);
        let wave = if t < 0.25 {
            4.0 * t
        } else if t < 0.75 {
            2.0 - 4.0 * t
        } else {
            4.0 * t - 4.0
        };
        match self {
            Self::Angle => (0.0, (ANGLE * wave).to_radians()),
            Self::Ratio => (-RATIO * wave, 0.0),
            Self::Combined => (-RATIO * wave, HELD.to_radians()),
            Self::Free => (0.0, 0.0),
        }
    }
}
