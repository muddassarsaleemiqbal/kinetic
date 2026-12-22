//! TY-04's hydroplaning half and TY-05's wet worn braking (`tyres.md` §7).

use kn_units::{Meters, MetersPerSecond, Pascals};

use super::{aquaplane, drag, drainage, grip, hydroplaning_speed, wet_grip};
use crate::reference::simpson;
use crate::thermal::Tread;

#[test]
fn hydroplaning_onset_at_220_kpa_in_2_mm() {
    // TY-04: 220 kPa, 2 mm of water, a new tread: 94.3 km/h, within 1e-4 of the law.
    let v = hydroplaning_speed(Pascals::from_kilopascals(220.0), Meters::new(2e-3), 1.0).value() * 3.6;
    let law = 6.36 * libm::sqrt(220.0);
    // Horne and Dreher's own form, 9 √p knots with p in psi.
    let knots = 9.0 * libm::sqrt(220.0 / 6.894_757) * 1.852;
    println!("V_H {v:.3} km/h; law {law:.3}; Horne & Dreher 9√p kn {knots:.3} ({:+.2} %)", (v - knots) / knots * 100.0);
    assert!((v - law).abs() <= 1e-4 * law);
    assert!((v - 94.3).abs() <= 0.05);
    assert!((v - knots).abs() <= 0.005 * knots);
    // Shallow water drains; deeper water and a worn tread bring it lower.
    assert!(hydroplaning_speed(Pascals::from_kilopascals(220.0), Meters::new(0.4e-3), 1.0).value().is_infinite());
    let worn = hydroplaning_speed(Pascals::from_kilopascals(220.0), Meters::new(2e-3), 0.2).value() * 3.6;
    assert!((worn - law * libm::pow(0.2, 0.2)).abs() < 1e-9);
}

#[test]
fn aquaplaning_ramps_smoothly_to_a_tenth() {
    let h = MetersPerSecond::new(25.0);
    assert!(aquaplane(MetersPerSecond::new(25.0), h) == 1.0);
    assert!((aquaplane(MetersPerSecond::new(25.0 * 1.35), h) - 0.1).abs() < 1e-12);
    assert!((aquaplane(MetersPerSecond::new(60.0), h) - 0.1).abs() < 1e-12);
    let mut last = 1.0;
    for i in 1..=35 {
        let g = aquaplane(MetersPerSecond::new(25.0 * (1.0 + 0.01 * f64::from(i))), h);
        assert!(g < last);
        last = g;
    }
}

/// The stopping distance from `from` km/h on a tread `depth` deep, 8 mm new, in `water`, at 220 kPa and a peak wet
/// friction of `mu` (ABS at the peak): `∫ v dv / (g μ(v))`.
fn stop(depth: f64, water: f64, from: f64, mu: f64) -> f64 {
    let tread = Tread::new(Meters::new(8e-3), 1.0).worn(Meters::new(8e-3 - depth));
    let p = Pascals::from_kilopascals(220.0);
    let d = Meters::new(water);
    simpson(|v| v / (9.806_65 * mu * grip(&tread, d, p, MetersPerSecond::new(v))), 0.0, from / 3.6, 2000)
}

#[test]
fn a_worn_tread_stops_half_as_far_again_in_the_wet() {
    // TY-05: ADAC / Continental, 80–0 km/h in the wet: new 8 mm against worn 1.6 mm, ~1.5× within 10 %. The worn tyre
    // at 1 mm of water is past its hydroplaning onset (78.5 km/h) at the start of the stop.
    for water in [1.0e-3, 1.5e-3] {
        let (new, worn) = (stop(8e-3, water, 80.0, 0.8), stop(1.6e-3, water, 80.0, 0.8));
        let ratio = worn / new;
        println!("{:.1} mm of water: new {new:.1} m, worn {worn:.1} m, ratio {ratio:.3} (ADAC ~1.5)", water * 1e3);
        assert!((ratio - 1.5).abs() <= 0.15);
    }
    // In water that drains, the tread's depth does not matter.
    let t = Tread::new(Meters::new(8e-3), 1.0);
    assert!(wet_grip(&t.worn(Meters::new(6.4e-3)), Meters::new(0.3e-3)) == 1.0);
    assert!((drainage(&t.worn(Meters::new(8e-3))) - 0.1).abs() < 1e-12);
}

/// 25 mm of water on a 0.2 m tread at 20 m/s: 0.75 × ½ × 1,000 × 400 × 0.005 = 750 N, and no more past the onset.
#[test]
fn water_drags_by_the_square_of_the_speed() {
    let (water, width) = (Meters::new(0.025), Meters::new(0.2));
    let at = |v: f64, onset: f64| drag(water, width, MetersPerSecond::new(v), MetersPerSecond::new(onset)).value();
    assert!((at(20.0, f64::INFINITY) - 750.0).abs() < 1e-9 && (at(-10.0, 25.0) - 187.5).abs() < 1e-9);
    assert!((at(40.0, 20.0) - 750.0).abs() < 1e-9);
    assert_eq!(
        drag(Meters::new(0.0), width, MetersPerSecond::new(20.0), MetersPerSecond::new(f64::INFINITY)).value(),
        0.0
    );
}
