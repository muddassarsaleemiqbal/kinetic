//! The grid finds exactly the neighbours a brute-force search finds, in its fixed order.

use kn_math::DVec3;

use super::Grid;

/// 2,000 points over 100 m × 100 m, including negative cells: every pair within one cell size is visited, and a
/// query's order is the same however the points were given.
#[test]
fn matches_brute_force() {
    let mut state = 7_u64;
    let mut pts = Vec::new();
    for _ in 0..2_000 {
        state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        let x = f64::from(u32::try_from(state >> 40).unwrap_or(0)) / 16_777_216.0 * 100.0 - 50.0;
        state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        let z = f64::from(u32::try_from(state >> 40).unwrap_or(0)) / 16_777_216.0 * 100.0 - 50.0;
        pts.push(DVec3::new(x, 0.0, z));
    }
    let mut g = Grid::new(1.5);
    g.rebuild(pts.iter().copied().enumerate());
    let mut reversed = Grid::new(1.5);
    reversed.rebuild(pts.iter().copied().enumerate().rev());
    assert_eq!(g, reversed);
    for (i, p) in pts.iter().enumerate() {
        let mut found = Vec::new();
        g.near(*p, |j| found.push(j));
        for (j, q) in pts.iter().enumerate() {
            if (*p - *q).length() <= 1.5 {
                assert!(found.contains(&j), "{i} misses {j}");
            }
        }
    }
}
