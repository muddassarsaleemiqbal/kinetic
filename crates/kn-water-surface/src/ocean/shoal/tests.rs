//! Shoaling against the tables, and a storm sea running in to a beach.

use kn_math::DVec3;
use kn_units::{Meters, Seconds};

use super::super::Ocean;
use super::{Mean, breaking_share};
use crate::spectrum::tests::hydw_02_sea;
use crate::{Tide, Water, WaterKind, WaterQuery, sample_water};

/// The shoaling coefficient of a deep-water wave where the depth is 0.01, 0.05, 0.10 and 0.157 of its deep-water length:
/// 1.435, 1.023, 0.933 and its least, 0.913 (*Shore Protection Manual*, US Army CERC, 1984, table C-1).
#[test]
fn a_wave_shoals_as_the_tables_say() {
    let omega = 0.8;
    let length = 2.0 * core::f64::consts::PI * crate::dispersion::GRAVITY / (omega * omega);
    let wave = Mean { omega, variance: 1.0, heading: [1.0, 0.0], fan: [[1.0, 0.0]; 9], depth: None };
    for (share, height) in [(0.01, 1.435), (0.05, 1.023), (0.1, 0.9327), (0.157, 0.913)] {
        let got = wave.over(share * length).height;
        assert!((got - height).abs() < 1e-3, "{share}: {got} against {height}");
    }
    assert_eq!(wave.over(4.0 * length), super::Local::SAME);
}

/// HYDW-02's sea, 3 m high in deep water, breaks as it runs in where it reaches `0.78 h`, about 4 m deep. Half way in it
/// is `0.78 d` high in what depth the set-up leaves it, and its surface's spread is that height's; at the still
/// waterline the mean stands `(K − κ²/16) h_b` up, 0.147 of the breaking depth by hand, and the beach is wet to there.
#[test]
fn a_storm_sea_breaks_and_piles_up_on_a_beach() {
    let ocean = Ocean::new(5, &hydw_02_sea(), None);
    let frame = ocean.frame(Seconds::new(20.0));
    let (open, breaking) = (ocean.significant_height().value(), frame.breaking);
    assert!((3.5..4.5).contains(&breaking), "{breaking}");
    assert!((frame.height(Meters::new(breaking)).value() / (0.78 * breaking) - 1.0).abs() < 1e-6);
    assert!((frame.height(Meters::new(500.0)).value() / open - 1.0).abs() < 1e-12);
    let half = Meters::new(0.5 * breaking);
    let deep = half.value() + frame.setup(half).value();
    let height = frame.height(half).value();
    assert!((height - 0.78 * deep).abs() < 1e-12 && deep > half.value());
    let points = (0..4096_u32).map(|i| (f64::from(i % 64) * 4.0, f64::from(i / 64) * 4.0));
    let square: f64 = points.map(|(x, z)| (frame.over(x, z, half).height - frame.setup(half).value()).powi(2)).sum();
    let spread = 4.0 * (square / 4096.0).sqrt();
    assert!((spread / height - 1.0).abs() < 0.15, "{spread} against {height}");
    let shore = frame.setup(Meters::ZERO).value();
    assert!((shore / breaking - 0.1478).abs() < 1e-3, "{}", shore / breaking);
    let water = Water {
        sea_level: Meters::ZERO,
        tide: Tide::default(),
        ocean: Some(&frame),
        current: DVec3::ZERO,
        lakes: &[],
        coast: None,
        inlets: &[],
        rivers: &[],
    };
    let at = |ground: f64| {
        let query = WaterQuery {
            pos: DVec3::new(31.0, 0.0, 17.0),
            ground_y: Meters::new(ground),
            rises: [0.0; 2],
            puddle: Meters::ZERO,
        };
        sample_water(&water, &query, Seconds::new(20.0))
    };
    let deep = at(-500.0);
    let same = frame.surface(31.0, 17.0);
    assert!(deep.surface_y.value() == same.height && deep.velocity == same.velocity && deep.broken == 0.0);
    let (wet, dry) = (at(0.9 * shore), at(1.5 * shore));
    assert!(wet.kind == WaterKind::Ocean && wet.broken > 0.9 && dry.kind == WaterKind::Dry, "{wet:?} {dry:?}");
}

/// Battjes and Janssen's share of breaking waves by hand: `Q` = 0.1 gives `r² = 0.9 / ln 10` = 0.390 9, and `Q` = 0.5 gives
/// 0.721 3; at the limit all break.
#[test]
fn more_waves_break_the_nearer_the_sea_is_to_its_limit() {
    for (share, square) in [(0.1, 0.390_865_f64), (0.5, 0.721_348)] {
        assert!((breaking_share(square.sqrt()) - share).abs() < 1e-5);
    }
    assert!(breaking_share(1.0) == 1.0 && breaking_share(0.3) == 0.0);
}
