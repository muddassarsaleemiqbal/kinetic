//! The snow cover, as machines change it (`terrain.md` §3.6).

use kn_terrain_soil::{SoilKind, ticks_in};
use kn_units::{Kilograms, KilogramsPerCubicMeter, KilogramsPerSquareMeter, Meters};

use super::World;
use crate::coord::{CELL, CellPos, PatchKey};
use crate::patch::SnowCover;

impl World {
    /// The snow cover at `cell`: none where the weather has laid none or no patch is made.
    #[must_use]
    pub fn snow(&self, cell: CellPos) -> SnowCover {
        self.patches.get(PatchKey::of(cell)).and_then(|p| p.snow(cell)).unwrap_or_default()
    }

    /// Clears the snow cover at `cell` down to `leave` over the ground and drops it, loose, on `to`: a plough's blade. The
    /// mass that leaves the cover is the mass dropped, to the tick.
    pub fn clear_snow(&mut self, cell: CellPos, leave: Meters, to: CellPos) {
        let cover = self.snow(cell);
        let kept = SnowCover::new(
            KilogramsPerSquareMeter::new(leave.value().max(0.0) * cover.density().value()),
            cover.density(),
        );
        if kept.mm >= cover.mm {
            return;
        }
        let area = CELL.value() * CELL.value();
        let taken = Kilograms::new((cover.mass().value() - kept.mass().value()) * area);
        let Some((ticks, _)) = ticks_in(taken) else { return };
        if let Some(patch) = self.patches.get_mut(PatchKey::of(cell)) {
            patch.set_snow(cell, kept);
            self.deposit_wide(to, SoilKind::Snow, ticks);
        }
    }

    /// Packs the snow cover at `cell` to `density` under a wheel, a cover denser than that staying as it is, and polishes its
    /// top by `glaze` steps of 255 ([`SnowCover::polish`]).
    pub fn pack_snow(&mut self, cell: CellPos, density: KilogramsPerCubicMeter, glaze: u8) {
        if let Some(patch) = self.patches.get_mut(PatchKey::of(cell))
            && let Some(cover) = patch.snow(cell)
        {
            patch.set_snow(cell, cover.packed(density).polish(glaze));
        }
    }
}
