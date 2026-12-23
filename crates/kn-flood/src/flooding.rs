//! A hull's compartments and openings stepped together against the sea (§6.2).
//!
//! Each step sounds the two sides of each opening at the hull's pose, moves the water the opening passes over the
//! step by the exact pairwise step ([`crate::transfer`]), and takes it from one side and gives it to the other, one
//! opening after another. Water is conserved exactly: what one compartment loses another gains, and only the sea is
//! unbounded. The design's 60 Hz rate (every fourth physics step) is the caller's.

use kn_math::{DQuat, DVec3};
use kn_units::{CubicMeters, KilogramsPerCubicMeter, Meters, MetersPerSecondSquared, Pascals, Seconds};

use crate::air::{Outside, pockets};
use crate::bulkhead::Bulkhead;
use crate::opening::{Opening, Room};
use crate::sounding::Compartment;
use crate::transfer::{Pocket, Side, transfer};

/// A hull's watertight compartments and the openings into and between them.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Flooding {
    compartments: Vec<Compartment>,
    openings: Vec<Opening>,
    /// The bulkheads between them that a flood can break.
    #[serde(default)]
    walls: Vec<Bulkhead>,
    /// The water's density and the air's pressure on it, which only rooms that shut their air in feel.
    #[serde(default = "sea_water")]
    outside: (KilogramsPerCubicMeter, Pascals),
}

/// Sea water at 15 °C (ITTC 2011) under a standard atmosphere.
const fn sea_water() -> (KilogramsPerCubicMeter, Pascals) {
    (KilogramsPerCubicMeter::new(1025.0), Pascals::new(101_325.0))
}

impl Flooding {
    /// The hull's `compartments` and `openings`; an opening naming a compartment the hull lacks passes nothing.
    #[must_use]
    pub fn new(compartments: Vec<Compartment>, openings: Vec<Opening>) -> Self {
        Self { compartments, openings, walls: Vec::new(), outside: sea_water() }
    }

    /// The same with bulkheads that can give way between its compartments.
    #[must_use]
    pub fn walled(mut self, walls: Vec<Bulkhead>) -> Self {
        self.walls = walls;
        self
    }

    /// The bulkheads that a flood can break, and those it has.
    #[must_use]
    pub fn bulkheads(&self) -> &[Bulkhead] {
        &self.walls
    }

    /// The same in water of `density` under air at `atmosphere`, in place of the sea's at 15 °C and a standard
    /// atmosphere.
    #[must_use]
    pub const fn within(mut self, density: KilogramsPerCubicMeter, atmosphere: Pascals) -> Self {
        self.outside = (density, atmosphere);
        self
    }

    /// Opens every room's hatches: its air is the atmosphere's from now on.
    pub fn vent(&mut self) {
        for compartment in &mut self.compartments {
            compartment.air = None;
        }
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

    /// Pours up to `volume` into compartment `room`, as much as it has space for; what went in.
    pub fn pour(&mut self, room: usize, volume: CubicMeters) -> CubicMeters {
        let Some(compartment) = self.compartments.get_mut(room) else { return CubicMeters::new(0.0) };
        let moved = CubicMeters::new(volume.value().clamp(0.0, compartment.space().value()));
        compartment.fill(moved);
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
        let (density, atmosphere) = self.outside;
        let outside = Outside::new(atmosphere, density, gravity, sea);
        let pockets = pockets(&mut self.compartments, &self.openings, pose, &outside, dt);
        self.breaks(&pockets, pose, outside.weight);
        let compartments = &mut self.compartments;
        for opening in &self.openings {
            let [first, second] = opening.between;
            let sides =
                (side((compartments, &pockets), first, pose, sea), side((compartments, &pockets), second, pose, sea));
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

    /// Breaks the bulkheads that the water and the air on their two sides fold, each an opening from then on.
    fn breaks(&mut self, pockets: &[Pocket], pose: (DVec3, DQuat), weight: f64) {
        for wall in self.walls.iter_mut().filter(|w| !w.gone) {
            let side = |room: usize| {
                let level = self.compartments.get(room)?.sound(pose).level.value();
                Some((level, pockets.get(room).copied().unwrap_or_default()))
            };
            let [a, b] = wall.between;
            let (Some(a), Some(b)) = (side(a), side(b)) else { continue };
            if wall.load([a, b], weight, pose) >= 1.0 {
                wall.gone = true;
                self.openings.push(wall.torn());
            }
        }
    }
}

/// One side of an opening at `pose`.
fn side(
    (compartments, pockets): (&[Compartment], &[Pocket]),
    room: Room,
    pose: (DVec3, DQuat),
    sea: Meters,
) -> Option<Side> {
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
                space: compartment.space(),
                air: pockets.get(i).copied().unwrap_or_default(),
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
