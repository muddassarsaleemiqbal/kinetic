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
                let does = around.stands_over(cell, around.at(cell).unwrap(), &limits(0.25, 25.0));
                assert!(is || !does, "{cell:?}");
                told += i32::from(is);
                stand += i32::from(does);
            }
        }
    }
    assert!(stand > 0 && told < 3 * 1_024, "{stand} {told}");
}

/// On ground with a pit in it 4 cells wide and shallow bumps besides, every crest that stands more than the least height over a toe on its lines is among those told as high, and
/// the squares out of the pit's reach are not.
#[test]
fn every_crest_high_over_a_toe_is_told() {
    let (mut seed, least) = (7u32, 500.0);
    for (px, pz) in [(20, 20), (7, 39), (40, 8), (0, 0)] {
        let mut next = || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            f64::from(seed >> 16) / 65_536.0 * 0.9 * least
        };
        let pit = |i: i64| (px..px + 4).contains(&(i % ACROSS)) && (pz..pz + 4).contains(&(i / ACROSS));
        let surfaces: Vec<f64> =
            (0..ACROSS * ACROSS).map(|i| next() - if pit(i) { 2.0 * least } else { 0.0 }).collect();
        let around = Around { from: CellPos::new(0, 0), surfaces, lowest: f64::NEG_INFINITY, rows: (0, WIDE) };
        let high = around.high(least);
        let mut stand = 0;
        for (z, row) in (MARCH..).zip(high) {
            for x in 0..PATCH_CELLS {
                let cell = CellPos::new(MARCH + x, z);
                let does = around.stands_over(cell, around.at(cell).unwrap(), &limits(0.0, least));
                assert!(row >> x & 1 == 1 || !does, "{cell:?}");
                stand += u32::from(does);
            }
        }
        let told: u32 = high.iter().map(|row| row.count_ones()).sum();
        // The pit's cells lie in four squares of eight by eight at most, and sixteen see those.
        assert!(stand > 0 && told < 1_024, "{stand} {told}");
    }
}

/// The steps through the lists are those of the directions.
#[test]
fn each_direction_steps_to_its_own_next_cell() {
    for (d, next) in DIRS.iter().zip(NEXT) {
        assert_eq!(i64::try_from(next).unwrap(), d.dz * ACROSS + d.dx);
    }
}
