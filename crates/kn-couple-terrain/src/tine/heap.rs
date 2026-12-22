//! The loose soil a tine goes under or through (`terrain.md` §3.7; `docs/decisions.md` §905): over the bank its weight presses on
//! the ground the lip breaks, Reece's surcharge; where the lip is above the bank it breaks the loose soil itself, which has its own
//! weight and the friction it lies at, and no cohesion.

use kn_terrain_soil::{SoilKind, SoilParams, TICK};
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground};
use kn_units::{Pascals, Radians};

use crate::cutter::f64_of;

/// The loose soil on a cell.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Heap {
    /// The kind most of it is.
    pub kind: SoilKind,
    /// How far its top stands over the lip, m.
    pub depth: f64,
    /// Its density, kg/m³, and what it weighs on each square metre under it, Pa.
    pub density: f64,
    pub weight: f64,
    /// The angle it lies at.
    lies: Radians,
}

impl Heap {
    /// What lies loose on `cell` for a lip at height `lip`, under gravity `g`; `None` where nothing does.
    pub(super) fn on(ground: &Ground, cell: CellPos, lip: f64, g: f64) -> Option<Self> {
        let loose = ground.loose_ticks(cell);
        let (kind, most) = SoilKind::ALL.into_iter().zip(loose).max_by_key(|&(_, n)| n)?;
        if most == 0 {
            return None;
        }
        let deep = ground.loose_deep(cell);
        let mass = TICK.value() * loose.iter().map(|&n| f64::from(n)).sum::<f64>() / (CELL.value() * CELL.value());
        let top = f64_of(ground.solid_units(cell)) * UNIT.value() + deep.value();
        Some(Self {
            kind,
            depth: top - lip,
            density: mass / deep.value().max(UNIT.value()),
            weight: mass * g,
            lies: ground.lies(cell, kind, deep),
        })
    }

    /// Its strength: what it lies at, and nothing to hold it together.
    pub(super) fn soil(&self) -> SoilParams {
        let own = self.kind.params();
        SoilParams {
            cohesion: Pascals::new(0.0),
            adhesion: Pascals::new(0.0),
            friction: self.lies,
            steel_friction: own.steel_friction.min(self.lies),
            ..*own
        }
    }
}
