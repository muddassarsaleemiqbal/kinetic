//! The drawn ground's square against what it must show (#120).

use kn_stress::terrain::benches::{Bench, Wetness};

use super::{QUADS, Span, ahead, round, shown, square, window};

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
    let sq = square(Some(span), [0.0; 2], QUADS);
    for (lo, hi) in [([2.0, 24.0], [6.0, 28.0]), ([2.0, 40.0], [6.0, 44.0]), ([8.0, 24.0], [12.0, 44.0])] {
        assert!(holds(sq, lo, hi), "{sq:?} misses {lo:?}-{hi:?}");
    }
    // The pads, at z 4 and 12 m, too.
    assert!(holds(sq, [6.0, 4.0], [6.0, 12.0]), "{sq:?}");
    println!("bench 5: shown {span:?}, square {sq:?}");
}

/// A bench that says how much of its ground is drawn has all it stands on that ground: the tractors of bench 16 stood in the sky.
#[test]
fn nothing_stands_past_the_ground_that_is_drawn() {
    let mut past = Vec::new();
    for bench in (1..=20).filter_map(Bench::numbered) {
        let site = bench.build(Wetness::Moist);
        let (Some(wants), Some(there)) = (round(bench), shown(&site)) else { continue };
        let (drawn, _) = window(&site, Some(wants), [0.0; 2]);
        let [west, north] = drawn.middle.map(|m| m - 0.5 * drawn.side);
        let ends = [west + drawn.side, north + drawn.side];
        println!("{bench:?}: {there:?} on {west} to {}, {north} to {}", ends[0], ends[1]);
        if west > there.lo[0] || north > there.lo[1] || there.hi[0] > ends[0] || there.hi[1] > ends[1] {
            past.push(bench);
        }
    }
    assert!(past.is_empty(), "{past:?}");
}

#[test]
fn the_square_keeps_its_least_and_greatest_side() {
    let (_, _, quad) = square(None, [0.0; 2], QUADS);
    assert!(quad * f64::from(QUADS) >= 16.0);
    let (_, _, quad) = square(Some(Span::new([0.0, 0.0], [200.0, 10.0])), [0.0; 2], QUADS);
    let whole = quad * f64::from(QUADS);
    assert!((212.0..260.0).contains(&whole), "{whole}");
}

#[test]
fn t5s_ground_is_drawn_round_the_vehicle_followed() {
    // T5 (`kn_stress::terrain::roads`): ten vehicles in lanes 12.8 km apart, staggered 1,024 m east, driving east at
    // 40 m/s. Their box is kilometres across, so the ground is drawn the most it can be round the one followed,
    // wherever it has got to; before the fix it was a 256 m square round the box's middle, between the lanes, and
    // the view was sky.
    let lanes: Vec<[f64; 2]> =
        (0..10).map(|i| [1_024.0 * f64::from(2 + i) - 800.0, 12_800.0 * (f64::from(i) + 0.5)]).collect();
    for t in [0.0, 10.0, 20.0, 60.0] {
        let at: Vec<[f64; 2]> = lanes.iter().map(|[x, z]| [x + 40.0 * t, *z]).collect();
        let span = at.iter().map(|&p| Span::new(p, p)).reduce(Span::join);
        for v in &at {
            let sq = square(span, *v, QUADS);
            // The vehicle and 100 m round it, ahead and behind, are on the drawn ground.
            assert!(holds(sq, [v[0] - 100.0, v[1] - 100.0], [v[0] + 100.0, v[1] + 100.0]), "{sq:?} misses {v:?}");
        }
    }
}

#[test]
fn a_free_camera_draws_the_ground_it_looks_at() {
    use bevy::prelude::Vec3;
    use kn_math::DVec3;
    // Looking down at 45° from 10 m up: the ground 10 m ahead.
    let [x, z] = ahead(DVec3::new(0.0, 10.0, 0.0), Vec3::new(0.0, -1.0, -1.0).normalize());
    assert!(x.abs() < 1e-5 && (z + 10.0).abs() < 1e-4, "{x} {z}");
    // Looking level or up, or down from high, no further than a quarter of the most drawn.
    let [_, z] = ahead(DVec3::new(0.0, 2.0, 0.0), Vec3::X.lerp(Vec3::Y, 0.1).normalize());
    assert!(z.abs() < 1e-9);
    let [x, _] = ahead(DVec3::new(0.0, 2.0, 0.0), Vec3::X);
    assert!((x - 64.0).abs() < 1e-9);
    let [_, z] = ahead(DVec3::new(0.0, 1_000.0, 0.0), Vec3::new(0.0, -0.1, -1.0).normalize());
    assert!((z + 64.0).abs() < 1e-4);
}
