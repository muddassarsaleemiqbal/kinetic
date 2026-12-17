//! The drawn ground's square against what it must show (#120).

use kn_stress::terrain::benches::{Bench, Wetness};

use super::{QUADS, Span, shown, square};

/// Whether the square `(west, north, quad)` holds the box from `lo` to `hi`.
fn holds((west, north, quad): (f64, f64, f64), lo: [f64; 2], hi: [f64; 2]) -> bool {
    let whole = quad * f64::from(QUADS);
    west <= lo[0] && hi[0] <= west + whole && north <= lo[1] && hi[1] <= north + whole
}

#[test]
fn bench_5_draws_both_pits_and_their_spoil() {
    // Bench 5's pits are 4 m squares at x 2-6 m, z 24-28 m (sand) and z 40-44 m (clay), their soil laid at x 8-12 m
    // (`kn_stress::terrain::benches::slopes`); before the fix the square ended about 18 m south, round the two pads.
    let site = Bench::numbered(5).unwrap().build(Wetness::Moist);
    let span = shown(&site).unwrap();
    let sq = square(Some(span));
    for (lo, hi) in [([2.0, 24.0], [6.0, 28.0]), ([2.0, 40.0], [6.0, 44.0]), ([8.0, 24.0], [12.0, 44.0])] {
        assert!(holds(sq, lo, hi), "{sq:?} misses {lo:?}-{hi:?}");
    }
    // The pads, at z 4 and 12 m, too.
    assert!(holds(sq, [6.0, 4.0], [6.0, 12.0]), "{sq:?}");
    println!("bench 5: shown {span:?}, square {sq:?}");
}

#[test]
fn the_square_keeps_its_least_and_greatest_side() {
    let (_, _, quad) = square(None);
    assert!(quad * f64::from(QUADS) >= 16.0);
    let (_, _, quad) = square(Some(Span::new([0.0, 0.0], [200.0, 10.0])));
    let whole = quad * f64::from(QUADS);
    assert!((212.0..260.0).contains(&whole), "{whole}");
}
