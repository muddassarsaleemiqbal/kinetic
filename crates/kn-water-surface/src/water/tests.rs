//! The water query's parts against hand values, and its precedence.

use kn_math::DVec3;
use kn_units::{Meters, Seconds};

use super::{FRESH_WATER, Lake, Reach, SEA_WATER, Station, Tide, Water, WaterKind, WaterQuery, manning, sample_water};

/// Manning's equation for a rectangular channel 20 m wide and 2 m deep, `n` = 0.035, `S` = 0.001: `R_h` = 1.6667 m
/// and `v = R_h^(2/3) S^(1/2) / n` = 1.270 080 m/s (hand calculation; Chow 1959 §5-6).
#[test]
fn manning_mean_velocity() {
    let v = manning(Meters::new(20.0), Meters::new(2.0), 0.035, 0.001);
    assert!((v - 1.270_080_131).abs() < 1e-8, "{v}");
}

fn reach() -> Reach {
    let station = |x: f64, surface: f64| Station {
        at: [x, 0.0],
        width: Meters::new(20.0),
        bed: Meters::new(surface - 2.0),
        surface: Meters::new(surface),
    };
    Reach { stations: vec![station(0.0, 10.0), station(1000.0, 9.0)], roughness: 0.035, slope: 0.001, plain: None }
}

/// Down the reach the surface falls between its stations, the water runs downstream at `1.25 v (1 − (2y/W)⁴)`: 1.5876
/// m/s on the centre line, 1.4884 m/s 5 m off it; the profile's mean over the width is Manning's 1.2701 m/s within
/// 1e-6 (Simpson, 2 000 panels); outside the banks there is no river.
#[test]
fn river_surface_and_cross_profile() {
    let r = reach();
    let (surface, centre) = r.at(250.0, 0.0).unwrap_or((f64::NAN, DVec3::ZERO));
    assert!((surface - 9.75).abs() < 1e-12 && (centre.x - 1.587_600_164).abs() < 1e-8 && centre.z == 0.0);
    let off = r.at(250.0, 5.0).map_or(f64::NAN, |(_, v)| v.x);
    assert!((off - 1.488_375_154).abs() < 1e-8, "{off}");
    let n = 2000_u32;
    let h = 20.0 / f64::from(n);
    let speed = |i: u32| r.at(250.0, -10.0 + h * f64::from(i)).map_or(0.0, |(_, v)| v.x);
    let inner: f64 = (1..n).map(|i| speed(i) * if i % 2 == 1 { 4.0 } else { 2.0 }).sum();
    let mean = (speed(0) + speed(n) + inner) * h / 3.0 / 20.0;
    assert!((mean - 1.270_080_131).abs() < 1e-6, "{mean}");
    assert!(r.at(250.0, 10.5).is_none() && r.at(-5.0, 0.0).is_none());
}

/// `M2` 1.2 m at phase 0.3 and `S2` 0.4 m at −1.1: three hours on the tide is 0.063 311 m (hand calculation with the
/// periods 12.420 601 2 h and 12 h).
#[test]
fn tide_is_its_two_constituents() {
    let tide = Tide { m2: (Meters::new(1.2), 0.3), s2: (Meters::new(0.4), -1.1) };
    let level = tide.level(Seconds::new(3.0 * 3600.0)).value();
    assert!((level - 0.063_311_227).abs() < 1e-8, "{level}");
}

/// An L-shaped lake holds a point in its arm and not one in its notch; a lake beats a river beats the sea beats a
/// puddle, and dry ground is dry; the sea is salt and the rest fresh.
#[test]
fn the_query_merges_water_by_precedence() {
    let lake = Lake {
        outline: vec![[0.0, 0.0], [100.0, 0.0], [100.0, 40.0], [40.0, 40.0], [40.0, 100.0], [0.0, 100.0]],
        surface: Meters::new(12.0),
    };
    assert!(lake.contains(20.0, 80.0) && !lake.contains(70.0, 70.0));
    let lakes = [lake];
    let rivers = [reach()];
    let water = Water {
        sea_level: Meters::ZERO,
        tide: Tide { m2: (Meters::new(1.0), 0.0), s2: (Meters::ZERO, 0.0) },
        ocean: None,
        current: DVec3::new(0.3, 0.0, 0.1),
        lakes: &lakes,
        rivers: &rivers,
    };
    let ask = |x: f64, z: f64, ground: f64, puddle: f64| {
        let q = WaterQuery { pos: DVec3::new(x, 0.0, z), ground_y: Meters::new(ground), puddle: Meters::new(puddle) };
        sample_water(&water, &q, Seconds::new(0.0))
    };
    let l = ask(20.0, 80.0, 8.0, 0.0);
    assert!(l.kind == WaterKind::Lake && l.depth.value() == 4.0 && l.density.value() == FRESH_WATER);
    assert!(ask(500.0, 0.0, 8.5, 0.0).kind == WaterKind::River);
    let sea = ask(3000.0, 0.0, -5.0, 0.2);
    assert!(sea.kind == WaterKind::Ocean && sea.surface_y.value() == 1.0 && sea.depth.value() == 6.0);
    assert!(sea.velocity == water.current && sea.density.value() == SEA_WATER);
    let p = ask(3000.0, 0.0, 3.0, 0.05);
    assert!(p.kind == WaterKind::Puddle && (p.depth.value() - 0.05).abs() < 1e-15);
    let d = ask(3000.0, 0.0, 3.0, 0.0);
    assert!(d.kind == WaterKind::Dry && d.depth.value() == 0.0 && d.surface_y.value() == 3.0);
}
