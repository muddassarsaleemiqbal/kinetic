//! A hull's compartments and openings stepped together against the sea (§6.2).
//!
//! Each step sounds the two sides of each opening at the hull's pose, moves the water the opening passes over the
//! step by the exact pairwise step ([`crate::transfer`]), and takes it from one side and gives it to the other, one
//! opening after another. Water is conserved exactly: what one compartment loses another gains, and only the sea is
//! unbounded. The design's 60 Hz rate (every fourth physics step) is the caller's.

use kn_math::{DQuat, DVec3};
use kn_units::{CubicMeters, Meters, MetersPerSecondSquared, Seconds};

use crate::opening::{Opening, Room};
use crate::sounding::Compartment;
use crate::transfer::{Side, transfer};

/// A hull's watertight compartments and the openings into and between them.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Flooding {
    compartments: Vec<Compartment>,
    openings: Vec<Opening>,
}

impl Flooding {
    /// The hull's `compartments` and `openings`; an opening naming a compartment the hull lacks passes nothing.
    #[must_use]
    pub fn new(compartments: Vec<Compartment>, openings: Vec<Opening>) -> Self {
        Self { compartments, openings }
    }

    /// The compartments.
    #[must_use]
    pub fn compartments(&self) -> &[Compartment] {
        &self.compartments
    }

    /// The openings.
    #[must_use]
    pub fn openings(&self) -> &[Opening] {
        &self.openings
    }

    /// The openings, to open, close or resize as doors swing and breaches grow.
    pub fn openings_mut(&mut self) -> &mut [Opening] {
        &mut self.openings
    }

    /// Pumps up to `volume` out of compartment `room` and overboard; what it moved. A room the hull lacks gives nothing.
    pub fn pump(&mut self, room: usize, volume: CubicMeters) -> CubicMeters {
        let Some(compartment) = self.compartments.get_mut(room) else { return CubicMeters::new(0.0) };
        let moved = CubicMeters::new(volume.value().max(0.0).min(compartment.water().value()));
        compartment.fill(CubicMeters::new(-moved.value()));
        moved
    }

    /// All the water inside.
    #[must_use]
    pub fn water(&self) -> CubicMeters {
        CubicMeters::new(self.compartments.iter().map(|c| c.water().value()).sum())
    }

    /// One step of `dt` with the hull at `pose` in a sea whose surface is at `sea`; each opening's flow over the step
    /// in order, positive from its first room to its second.
    pub fn step(
        &mut self,
        pose: (DVec3, DQuat),
        sea: Meters,
        dt: Seconds,
        gravity: MetersPerSecondSquared,
    ) -> Vec<CubicMeters> {
        let mut flows = Vec::with_capacity(self.openings.len());
        let compartments = &mut self.compartments;
        for opening in &self.openings {
            let [first, second] = opening.between;
            let sides = (side(compartments, first, pose, sea), side(compartments, second, pose, sea));
            let moved = match sides {
                (Some(a), Some(b)) if first != second => transfer(&opening.place(pose), (a, b), dt, gravity),
                _ => CubicMeters::new(0.0),
            };
            give(compartments, first, CubicMeters::new(-moved.value()));
            give(compartments, second, moved);
            flows.push(moved);
        }
        flows
    }
}

/// One side of an opening at `pose`.
fn side(compartments: &[Compartment], room: Room, pose: (DVec3, DQuat), sea: Meters) -> Option<Side> {
    match room {
        Room::Sea => Some(Side::sea(sea)),
        Room::Compartment(i) => {
            let compartment = compartments.get(i)?;
            let sounding = compartment.sound(pose);
            let water = compartment.water();
            Some(Side {
                level: sounding.level,
                area: Some(sounding.area),
                water,
                space: CubicMeters::new(compartment.capacity().value() - water.value()),
            })
        }
    }
}

fn give(compartments: &mut [Compartment], room: Room, volume: CubicMeters) {
    if let Room::Compartment(i) = room
        && let Some(compartment) = compartments.get_mut(i)
    {
        compartment.fill(volume);
    }
}
