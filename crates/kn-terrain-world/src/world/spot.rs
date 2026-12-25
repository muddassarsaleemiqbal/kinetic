//! One cell of the ground, its patch looked up once for all that is asked of it.

use kn_terrain_soil::{Condition, MELTING_POINT, SoilKind};
use kn_units::{Meters, Pascals};

use crate::coord::{CellPos, PATCH_CELLS, PatchKey, UNIT};
use crate::fill::Layer;
use crate::patch::{FinePatch, SnowCover};
use crate::press::decode;
use crate::strata::Strata;
use crate::world::World;

/// A cell of a [`World`], for asking many things of: each answer is the world's own of the same name, without another look for the patch.
#[derive(Clone, Copy)]
pub struct Spot<'a> {
    world: &'a World,
    cell: CellPos,
    patch: Option<&'a FinePatch>,
    /// The macro ground's height, 40 µm units, where the patch is not made; nought where it is, which has its own.
    macro_units: i64,
}

impl World {
    /// The cell `cell`, looked up.
    #[must_use]
    pub fn spot(&self, cell: CellPos) -> Spot<'_> {
        let patch = self.patches.get(PatchKey::of(cell));
        let macro_units = if patch.is_some() { 0 } else { self.ground.height_units(cell) };
        Spot { world: self, cell, patch, macro_units }
    }
}

impl<'a> Spot<'a> {
    /// `cell` of `world` on its `patch`, or where that is not made on the macro ground, `macro_units` high there.
    pub(crate) const fn on(world: &'a World, cell: CellPos, patch: Option<&'a FinePatch>, macro_units: i64) -> Self {
        Self { world, cell, patch, macro_units }
    }

    /// Its cell.
    #[must_use]
    pub const fn cell(&self) -> CellPos {
        self.cell
    }

    /// [`World::solid_units`].
    #[must_use]
    pub fn solid_units(&self) -> i64 {
        self.patch.and_then(|p| p.bank(self.cell)).map_or(self.macro_units, i64::from)
    }

    /// [`World::original_units`].
    #[must_use]
    pub fn original_units(&self) -> i64 {
        self.patch.and_then(|p| p.original(self.cell)).map_or(self.macro_units, i64::from)
    }

    /// The solid ground's height and the macro ground's, 40 µm units.
    #[must_use]
    pub fn heights(&self) -> [i64; 2] {
        match self.patch.and_then(|p| Some([p.bank(self.cell)?, p.original(self.cell)?])) {
            Some(both) => both.map(i64::from),
            None => [self.macro_units; 2],
        }
    }

    /// [`World::surface`].
    #[must_use]
    pub fn surface(&self) -> f64 {
        let solid = i32::try_from(self.solid_units()).map_or(0.0, f64::from);
        (solid + self.world.loose_high(self.cell)) * UNIT.value()
    }

    /// [`World::strata`].
    #[must_use]
    pub fn strata(&self) -> Option<&'a Strata> {
        let ground = &self.world.ground;
        let index = self.patch.and_then(|p| p.strata(self.cell));
        ground.strata(index.unwrap_or_else(|| ground.strata_index(self.cell)))
    }

    /// [`World::moisture`].
    #[must_use]
    pub fn moisture(&self) -> u8 {
        let laid = self.patch.and_then(|p| p.moisture_frost(self.cell));
        laid.map_or_else(|| self.world.ground.base_moisture(self.cell), |(m, _)| m)
    }

    /// [`World::condition`].
    #[must_use]
    pub fn condition(&self) -> Condition {
        let wet = Condition::wet(f64::from(self.moisture()) / 255.0);
        let Some(patch) = self.patch else { return wet };
        let depths = patch.depths(self.cell);
        if depths.frozen == 0 {
            return wet;
        }
        let skin = f64::from(patch.road().temperature_ck) / 100.0;
        let under = if skin > 0.0 { 0.5 * (MELTING_POINT.value() - skin) } else { 0.0 };
        Condition {
            frozen: Meters::new(f64::from(depths.frozen) * 1e-9),
            thawed: Meters::new(f64::from(depths.thawed) * 1e-9),
            chill: under.max(1.0),
            ..wet
        }
    }

    /// [`World::preconsolidation`].
    #[must_use]
    pub fn preconsolidation(&self) -> Pascals {
        self.patch.and_then(|p| p.compaction(self.cell)).map_or(Pascals::new(0.0), decode)
    }

    /// [`World::dug_units`].
    #[must_use]
    pub fn dug_units(&self) -> i64 {
        self.patch.map_or(0, |p| i64::from(p.dug(self.cell)))
    }

    /// [`World::laid_units`].
    #[must_use]
    pub fn laid_units(&self) -> i64 {
        self.patch.map_or(0, |p| i64::from(p.laid(self.cell)))
    }

    /// [`World::snow`].
    #[must_use]
    pub fn snow(&self) -> SnowCover {
        self.patch.and_then(|p| p.snow(self.cell)).unwrap_or_default()
    }

    /// [`World::fill`].
    #[must_use]
    pub fn fill(&self) -> &'a [Layer] {
        self.patch.filter(|p| !p.fill.is_empty()).map_or(&[], |p| p.fill.at(self.cell.in_patch()))
    }

    /// [`World::fill_units`].
    #[must_use]
    pub fn fill_units(&self) -> i64 {
        self.fill().iter().map(|l| i64::from(l.units)).sum()
    }

    /// [`World::fill_at`].
    #[must_use]
    pub fn fill_at(&self, height: i64) -> Option<&'a Layer> {
        let mut top = self.solid_units();
        self.fill().iter().rev().find(|layer| {
            top -= i64::from(layer.units);
            height > top
        })
    }

    /// [`World::kind_at`].
    #[must_use]
    pub fn kind_at(&self, height: i64) -> Option<SoilKind> {
        if let Some(layer) = self.fill_at(height) {
            return Some(layer.kind);
        }
        let [solid, original] = self.heights();
        self.strata()?.kind_at(original - height.min(solid - self.fill_units()))
    }

    /// [`World::originals_round`].
    #[must_use]
    pub fn originals_round(&self) -> [i64; 4] {
        let cell = self.cell;
        let round = [(-1, 0), (1, 0), (0, -1), (0, 1)].map(|(x, z)| CellPos::new(cell.x + x, cell.z + z));
        let inside = 1..PATCH_CELLS - 1;
        if inside.contains(&cell.x.rem_euclid(PATCH_CELLS))
            && inside.contains(&cell.z.rem_euclid(PATCH_CELLS))
            && let Some(patch) = self.patch
        {
            return round.map(|c| patch.original(c).map_or_else(|| self.world.ground.height_units(c), i64::from));
        }
        if self.patch.is_none()
            && inside.contains(&cell.x.rem_euclid(PATCH_CELLS))
            && inside.contains(&cell.z.rem_euclid(PATCH_CELLS))
        {
            return self.world.ground.heights_at(cell, round);
        }
        round.map(|c| self.world.original_units(c))
    }
}
