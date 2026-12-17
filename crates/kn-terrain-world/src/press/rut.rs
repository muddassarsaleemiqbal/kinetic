//! A rut pressed into a cell: everything above the rut's floor, loose soil first and then bank, is pushed aside
//! (`terrain.md` §3.3, "volume-conserving rut displacement").
//!
//! The design compacts a soil's fraction `ε_comp_max` of the rut's volume in place and pushes the rest into the
//! berms. Soil compacted in place must keep its mass in the cell, which needs the fill layer (§2.4) that is not built
//! yet, so for now every tick goes to the berms (`docs/decisions.md` §140): the berms stand higher than the design's by
//! that fraction (at most 8 % of the rut's volume on bank sand and gravel, 3 % on wet clay, 22 % on loose loam), and
//! no tick is lost.

use kn_terrain_soil::SoilKind;
use kn_units::Pascals;

use crate::coord::CellPos;
use crate::relax::{floor_u64, loose_units};
use crate::world::World;

impl World {
    /// Presses `cell` down to `floor` (40 µm units) under `pressure`: the loose soil above the floor is lifted off
    /// in proportion to its height, then the bank above it is cut to the floor (never below bedrock), and the cell
    /// remembers the pressure. Returns the ticks pushed out, by kind, for the berms.
    pub fn press(&mut self, cell: CellPos, floor: i64, pressure: Pascals) -> [u64; 8] {
        let mut out = [0u64; 8];
        let solid = self.solid_units(cell);
        let loose = self.loose_ticks(cell);
        let thick = loose_units(loose);
        let above = f64_of(solid) + thick - f64_of(floor);
        if above <= 0.0 {
            self.remember(cell, pressure);
            return out;
        }
        if thick > 0.0 {
            let share = (above / thick).min(1.0);
            let lifted = self.lift_loose(cell);
            for ((o, kind), n) in out.iter_mut().zip(SoilKind::ALL).zip(lifted) {
                let take = if share >= 1.0 { u64::from(n) } else { floor_u64(f64::from(n) * share).unwrap_or(0) };
                *o = take;
                self.deposit_wide(cell, kind, u64::from(n) - take.min(u64::from(n)));
            }
        }
        if floor < solid
            && let Some((lower, ticks)) = self.cut_ticks(cell, solid - floor)
            && let Ok(bank) = i32::try_from(solid - lower)
        {
            self.set_bank(cell, bank);
            for (o, t) in out.iter_mut().zip(ticks) {
                *o += t;
            }
        }
        self.remember(cell, pressure);
        out
    }
}

/// `n` as an `f64` (exact below 2⁵³; the ground's heights are far inside it).
fn f64_of(n: i64) -> f64 {
    i32::try_from(n).map_or_else(|_| if n < 0 { f64::from(i32::MIN) } else { f64::from(i32::MAX) }, f64::from)
}
