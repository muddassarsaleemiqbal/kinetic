//! The tests a vehicle can be put to.

use kn_tyre::season::Season;
use kn_units::{Meters, MetersPerSecond};

use super::super::kerb::Struck;
use super::super::lines::Hoses;
use super::super::rusty::{self, Bumps};
use super::super::towed::{Aid, Latch, Towed};
use super::{TOWN_SPEED, WATER};

/// A test.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Test {
    /// ISO 3888-2's lane change, entered at so many m/s.
    LaneChange(f64),
    /// ISO 4138's circle.
    #[default]
    Skidpad,
    /// A full stop.
    Brake {
        /// From 80 km/h on a wet road, or from 100 on a dry one.
        wet: bool,
        /// On treads at the legal limit, or new ones.
        worn: bool,
        /// With ABS, or its wheels left to lock.
        abs: bool,
    },
    /// A full stop, ABS working, from any speed on any film.
    Stop(Stop),
    /// A full stop in a frost of −10 °C from 50 km/h, ABS working.
    Frost(Frost),
    /// Standing braked on 20°.
    Park,
    /// Over a ramp onto a pontoon afloat, to stop on it.
    Ferry,
    /// Driven straight on with a front wheel's nuts only run up by hand.
    Loose,
    /// Held at a speed with something on its ball, which a gust sets swinging, then braked to a stop. For the cars, not the trucks.
    Tow {
        /// The speed, m/s.
        speed: f64,
        /// What is towed.
        towed: Towed,
        /// What is there against its snaking.
        aid: Aid,
        /// How it was coupled up: over speed bumps where it is not latched, and with no gust.
        latch: Latch,
    },
    /// Over speed bumps with a front spring rusted through its coat, until it breaks.
    Rusty,
    /// Straight on at a speed into a kerb with the left wheels.
    Kerb {
        /// The speed, m/s.
        speed: f64,
        /// Which.
        struck: Struck,
    },
    /// Straight on at a speed with a front tyre cut.
    Flat {
        /// The speed, m/s.
        speed: f64,
        /// Whether its tyres run flat.
        run_flat: bool,
    },
    /// From a stand at full throttle, its clutch dropped, on a dry road or a wet one.
    Launch {
        /// Whether it is wet.
        wet: bool,
    },
    /// An articulated truck's full stop from 80 km/h on a wet bend of 400 m, its wheel held where it was and one axle's anti-lock out, or
    /// none.
    Fold(Option<Axle>),
    /// An articulated truck's run from 80 km/h with one of its trailer's air lines torn: its foot off the pedal where that is the supply, else hard
    /// down.
    Lines(Hoses),
    /// An articulated truck at a walk round a circle of 12.5 m to its outer front corner.
    Turn,
    /// Driven by hand.
    Free,
}

/// Which of an articulated truck's axles lock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axle {
    /// The tractor's front axle.
    Steer,
    /// The tractor's rear axle.
    Drive,
    /// The trailer's three.
    Trailer,
}

/// A frosty road and what the vehicle is shod with.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Frost {
    /// Whether packed snow lies on it.
    pub snow: bool,
    /// What its tyres are made for.
    pub season: Season,
}

/// A stop's start and its road.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stop {
    /// The speed the brakes go on at.
    pub from: MetersPerSecond,
    /// The water over the road's texture.
    pub water: Meters,
    /// The ice in it.
    pub ice: Meters,
    /// On treads at the legal limit, or new ones.
    pub worn: bool,
    /// The frost it is in, if it is.
    pub frost: Option<Frost>,
}

impl Test {
    /// The speed bumps on its road.
    pub(super) fn bumps(self) -> Option<Bumps> {
        match self {
            Self::Rusty => Some(rusty::LOW),
            Self::Tow { latch: Latch::Open | Latch::Bare, .. } => Some(rusty::HUMPS),
            _ => None,
        }
    }

    /// The stop this test is, if it is one.
    pub(super) fn stop(self) -> Option<Stop> {
        match self {
            Self::Brake { wet, worn, .. } => Some(Stop {
                from: MetersPerSecond::new(if wet { 80.0 } else { 100.0 } / 3.6),
                water: if wet { WATER } else { Meters::new(0.0) },
                ice: Meters::new(0.0),
                worn,
                frost: None,
            }),
            Self::Frost(frost) => Some(Stop {
                from: TOWN_SPEED,
                water: Meters::new(0.0),
                ice: Meters::new(0.0),
                worn: false,
                frost: Some(frost),
            }),
            Self::Stop(stop) => Some(stop),
            Self::Fold(_) => {
                let (from, ice) = (MetersPerSecond::new(80.0 / 3.6), Meters::new(0.0));
                Some(Stop { from, water: WATER, ice, worn: false, frost: None })
            }
            Self::Lines(_) => {
                let (from, dry) = (MetersPerSecond::new(80.0 / 3.6), Meters::new(0.0));
                Some(Stop { from, water: dry, ice: dry, worn: false, frost: None })
            }
            Self::LaneChange(_)
            | Self::Skidpad
            | Self::Park
            | Self::Ferry
            | Self::Loose
            | Self::Rusty
            | Self::Kerb { .. }
            | Self::Flat { .. }
            | Self::Launch { .. }
            | Self::Tow { .. }
            | Self::Turn
            | Self::Free => None,
        }
    }
}
