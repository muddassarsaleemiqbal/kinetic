use kn_terrain_soil::SoilKind;

use crate::coord::{CellPos, PatchKey};
use crate::macro_tile::MacroMap;
use crate::strata::Strata;
use crate::world::World;

#[test]
fn a_trench_bakes_onto_its_macro_cells_and_a_scuff_does_not() {
    let mut w = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 100_000)])));
    // The first macro cell dug 1 m on every fine cell; the second dug 4 cm.
    for z in 0..16 {
        for x in 0..16 {
            let c = CellPos::new(x, z);
            w.set_bank(c, i32::try_from(w.solid_units(c) - 25_000).unwrap());
            let d = CellPos::new(x + 16, z);
            w.set_bank(d, i32::try_from(w.solid_units(d) - 1_000).unwrap());
        }
    }
    w.bake(PatchKey::of(CellPos::new(0, 0)));
    assert_eq!(w.baked().at(0, 0), -1000);
    assert_eq!(w.baked().at(1, 0), 0);
    assert_eq!(w.baked().len(), 1);
    // At 8 m, the one baked cell is a sixteenth of the mean.
    assert_eq!(w.baked().mean(1, 0, 0), -1000 / 16);
}
