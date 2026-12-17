use crate::coord::{BlockKey, CellPos, PatchKey, TileKey};

#[test]
fn keys_give_back_their_coordinates_and_sort_along_the_z_curve() {
    for (x, z) in [(0, 0), (-1, -1), (5, -7), (-100_000, 250_000), (255_999, -256_000)] {
        assert_eq!(TileKey::at(x, z).coords(), (x, z));
    }
    let c = CellPos::new(-17, 33);
    assert_eq!(BlockKey::of(c).coords(), (-2, 2));
    assert_eq!(PatchKey::of(c).coords(), (-1, 1));
    assert_eq!(BlockKey::of(c).origin(), CellPos::new(-32, 32));
    assert_eq!(c.in_block(), 16 + 15);
    // The Z-curve: (0,0) < (1,0) < (0,1) < (1,1) < (2,0).
    let k = |x, z| TileKey::at(x, z);
    assert!(k(0, 0) < k(1, 0) && k(1, 0) < k(0, 1) && k(0, 1) < k(1, 1) && k(1, 1) < k(2, 0));
}
