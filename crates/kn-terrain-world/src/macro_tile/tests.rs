use crate::coord::CellPos;
use crate::macro_tile::{MacroCell, MacroMap, MacroTile};

#[test]
fn a_plane_interpolates_exactly_at_every_fine_cell() {
    // A plane rising 1 mm a metre east and 2 mm a metre south: 2 mm and 4 mm a 2 m node.
    let mut map = MacroMap::flat(0, crate::strata::Strata::new(&[]));
    let mut tile = MacroTile::filled(MacroCell::default());
    for j in 0..128 {
        for i in 0..128 {
            tile.cell_mut(i, j).unwrap().elevation_mm = i32::try_from(2 * i + 4 * j).unwrap();
        }
    }
    map.set_tile(0, 0, tile);
    for (x, z) in [(0, 0), (1, 0), (15, 15), (16, 31), (777, 1000)] {
        // The centre of cell (x, z) is (x + 0.5)/8 m east: (x + 0.5)/8 mm, ×25 units a mm, plus twice that south.
        let exact = 25 * (2 * x + 1 + 2 * (2 * z + 1)); // in sixteenths of a unit
        assert_eq!(map.height_units(CellPos::new(x, z)), exact / 16, "cell ({x}, {z})");
    }
}

#[test]
fn ground_no_tile_covers_is_the_base_height() {
    let map = MacroMap::flat(-1234, crate::strata::Strata::new(&[]));
    assert_eq!(map.height_units(CellPos::new(-5_000_000, 9)), -1234 * 25);
}
