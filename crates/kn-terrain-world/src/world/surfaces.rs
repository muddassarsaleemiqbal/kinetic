//! A whole patch's heights at once, for what looks at all of them: the patch and its loose blocks are found once.

use super::World;
use crate::coord::{BLOCK_CELLS, BlockKey, CellPos, PATCH_CELLS, PatchKey, UNIT};
use crate::relax::loose_units;

impl World {
    /// The surface on every cell of the patch `key`, solid and loose, m, row by row: [`Self::surface`] for each.
    #[must_use]
    pub fn surfaces(&self, key: PatchKey) -> Vec<f64> {
        let o = key.origin();
        let Some(patch) = self.patch(key) else {
            let rows = (0..PATCH_CELLS).flat_map(|z| (0..PATCH_CELLS).map(move |x| CellPos::new(o.x + x, o.z + z)));
            return rows.map(|cell| self.surface(cell)).collect();
        };
        let mut heights: Vec<f64> = patch.banks().iter().map(|&bank| f64::from(bank)).collect();
        let along = || (0..PATCH_CELLS / BLOCK_CELLS).map(|b| b * BLOCK_CELLS);
        for from in along().flat_map(|z| along().map(move |x| CellPos::new(o.x + x, o.z + z))) {
            let Some(block) = self.loose.get(BlockKey::of(from)) else { continue };
            for cell in
                (0..BLOCK_CELLS).flat_map(|z| (0..BLOCK_CELLS).map(move |x| CellPos::new(from.x + x, from.z + z)))
            {
                if let Some(height) = heights.get_mut(cell.in_patch()) {
                    *height += loose_units(block.cell(cell.in_block()));
                }
            }
        }
        heights.iter_mut().for_each(|height| *height *= UNIT.value());
        heights
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{MacroMap, Strata};
    use kn_terrain_soil::SoilKind;

    /// A patch's heights together are its cells' one by one, over a dug hole, a heap and ground nobody has made yet.
    #[test]
    fn a_patchs_heights_are_its_cells() {
        let mut world = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 50_000)])));
        let key = PatchKey::at(3, -2);
        let o = key.origin();
        for x in 0..20 {
            let cell = CellPos::new(o.x + x, o.z + 7);
            let units = i32::try_from(world.solid_units(cell)).unwrap();
            world.make(key);
            world.set_bank(cell, units - 1_000);
            assert!(world.deposit(CellPos::new(o.x + x, o.z + 15), SoilKind::Sand, 90_000));
        }
        for key in [key, PatchKey::at(40, 40)] {
            let o = key.origin();
            for (i, height) in (0..).zip(world.surfaces(key)) {
                let cell = CellPos::new(o.x + i % PATCH_CELLS, o.z + i / PATCH_CELLS);
                assert_eq!(height, world.surface(cell), "{cell:?}");
            }
        }
    }
}
