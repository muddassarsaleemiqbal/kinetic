use super::*;

/// On rough ground whose steps sit about the gentlest slope, every crest that has a toe steep enough under it is among those told as steep, and most others are not.
#[test]
fn every_crest_over_a_steep_toe_is_told() {
    let from = CellPos::new(0, 0);
    let (mut seed, mut told, mut stand) = (7u32, 0, 0);
    for rough in [300.0, 900.0, 3_000.0] {
        let mut next = || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            f64::from(seed >> 16) / 65_536.0 * rough
        };
        let surfaces: Vec<f64> = (0..ACROSS * ACROSS).map(|_| next()).collect();
        let lowest = surfaces.iter().copied().fold(f64::INFINITY, f64::min);
        let around = Around { from, surfaces, lowest, rows: (0, WIDE) };
        let steep = around.steep(0.25);
        for (z, row) in (MARCH..).zip(steep) {
            for x in 0..PATCH_CELLS {
                let cell = CellPos::new(MARCH + x, z);
                let is = row >> x & 1 == 1;
                let does = around.stands_over(cell, around.at(cell).unwrap(), (0.25, 25.0));
                assert!(is || !does, "{cell:?}");
                told += i32::from(is);
                stand += i32::from(does);
            }
        }
    }
    assert!(stand > 0 && told < 3 * 1_024, "{stand} {told}");
}
