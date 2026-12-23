use kn_terrain_soil::SoilKind;
use kn_units::{Meters, MetersPerSecond, Seconds};

use crate::coord::CellPos;
use crate::macro_tile::MacroMap;
use crate::parcel::advance_parcels;
use crate::strata::Strata;
use crate::world::World;

#[test]
fn a_parcel_thrown_level_lands_where_its_flight_time_says_with_every_tick() {
    // From 2 m up at 3 m/s east: t = √(2h/g) = 0.6386 s, so it lands about 1.916 m east (cell 15).
    let mut w = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 50_000)])));
    let m = Meters::new;
    w.launch(SoilKind::Loam, 1_000_000, [m(0.01), m(2.0), m(0.01)], [3.0, 0.0, 0.0].map(MetersPerSecond::new));
    let mut steps = 0;
    while advance_parcels(&mut w, Seconds::new(1.0 / 240.0)) == 0 {
        steps += 1;
        assert!(steps < 1000, "never landed");
    }
    // Semi-implicit Euler drops n(n + 1)·g·h²/2 after n steps of h; the first n with n(n + 1) ≥ 2·2 m/(g h²) =
    // 23,494.5 is 153 (153 × 154 = 23,562), 0.6375 s, against the exact 0.6386 s.
    assert_eq!(steps + 1, 153);
    let cell = CellPos::new(15, 0);
    assert_eq!(w.loose_ticks(cell)[SoilKind::Loam.index()], 1_000_000);
    assert_eq!(w.total().total(), 1_000_000);
    assert!(w.parcels().is_empty());
}

/// 800 kg of clay let go at once stands as a mound, a cone of 35° no higher than its volume asks, `h = (3 V tan² θ / π)^⅓`, and not as a 30 m
/// spire on one cell; the same in 200 clods that land together, or one after another.
#[test]
fn a_load_lands_as_a_mound() {
    for (clods, apart) in [(1, 0.0), (200, 0.0), (200, 0.05)] {
        lands(clods, apart);
    }
}

/// 800 kg of clay in `clods`, each `apart` over the last, m.
fn lands(clods: u32, apart: f64) {
    let mut w = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 50_000)])));
    let m = Meters::new;
    let each = u32::try_from(kn_terrain_soil::ticks_in(kn_units::Kilograms::new(800.0)).unwrap().0).unwrap() / clods;
    let ground = w.surface(CellPos::new(0, 0));
    for k in 0..clods {
        let up = m(ground + 0.01 + apart * f64::from(k));
        w.launch(SoilKind::Clay, each, [m(0.06), up, m(0.06)], [0.0; 3].map(MetersPerSecond::new));
    }
    while !w.parcels().is_empty() {
        let _ = advance_parcels(&mut w, Seconds::new(1.0 / 240.0));
    }
    let high = |w: &World, x: i64| w.surface(CellPos::new(x, 0)) - ground;
    let cells = || (-20..=20).flat_map(|x| (-20..=20).map(move |z| CellPos::new(x, z)));
    let volume: f64 = cells().map(|c| (w.surface(c) - ground) * 0.125 * 0.125).sum();
    let cone = libm::cbrt(3.0 * volume * 0.49 / core::f64::consts::PI);
    println!("{clods} clods: {volume:.3} m3 stands {:.3} m high, a cone {cone:.3} m", high(&w, 0));
    assert!((high(&w, 0) / cone - 1.0).abs() < 0.1 && high(&w, 12) <= 0.0);
    assert_eq!(w.total().total(), u64::from(each) * u64::from(clods));
}
