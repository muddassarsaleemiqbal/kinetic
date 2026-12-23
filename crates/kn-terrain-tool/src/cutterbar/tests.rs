//! The bar against hand sums and its makers' figures.

use super::*;

const FULL: RadiansPerSecond = RadiansPerSecond::new(RATED);

fn at(kmh: f64) -> MetersPerSecond {
    MetersPerSecond::new(kmh / 3.6)
}

/// At 3,000 rpm its knives go at 83 m/s. At 12 km/h each takes 33 mm of ground and leaves nothing; at 20 km/h it would take 56 mm and leaves a seventh standing. The bar takes some 40 kW
/// at 12 km/h, a quarter of it with nothing to cut.
#[test]
fn it_cuts_and_takes_what_its_makers_say() {
    let mut bar = Cutterbar::new(CutterbarSpec::standard());
    assert!((bar.spec().tips(FULL).value() - 83.3).abs() < 0.1 && (bar.spec().width().value() - 3.2).abs() < 1e-9);
    assert!(bar.leaves(0, at(12.0), FULL) <= 1e-12);
    let bite = 2.0 * PI * at(20.0).value() / (2.0 * RATED);
    assert!((bar.leaves(0, at(20.0), FULL) - (1.0 - 0.048 / bite)).abs() < 1e-9);
    let kw = |bar: &Cutterbar| bar.takes(&Sward::FIRST_CUT, at(12.0), FULL).map(|w| 1e-3 * w.value());
    let [churns, severs, throws] = kw(&bar);
    println!("{churns:.1} {severs:.1} {throws:.1} kW");
    assert!((35.0..45.0).contains(&(churns + severs + throws)) && churns < 0.3 * (churns + severs + throws));
    bar.wear(1.5e4);
    assert!((kw(&bar)[1] / severs - 155.0 / 82.0).abs() < 1e-6);
    // Its PTO let down to a third, its knives go at 28 m/s and push half of it over.
    let slow = bar.leaves(0, at(4.0), RadiansPerSecond::new(RATED / 3.0));
    assert!((0.3..0.7).contains(&slow), "{slow}");
}

/// A stone of 6 cm weighs 0.3 kg: the blow is `½ · 0.086 · 83.3²` = 297 J, half of it square on, and the knife's steel takes 77: it breaks, and its disc then leaves a third
/// standing. One of 5.2 cm only nicks it, a smaller one is mown over, and one of 10 cm shears the disc's hub.
#[test]
fn stones_break_knives_and_shear_hubs() {
    let mut bar = Cutterbar::new(CutterbarSpec::standard());
    assert_eq!(bar.strike(0, Meters::new(0.04), FULL), None);
    assert_eq!(bar.strike(1, Meters::new(0.052), FULL), Some(Struck::Nicked));
    assert_eq!(bar.strike(2, Meters::new(0.06), FULL), Some(Struck::Broken));
    let left = bar.leaves(2, at(12.0), FULL);
    assert!((left - (1.0 - 0.048 / (2.0 * PI * at(12.0).value() / RATED))).abs() < 1e-9 && left > 0.25);
    // The knife left over it pulls its disc about with 0.12 kg at 0.217 m: 2.6 kN, fifty times a second.
    assert!((bar.shakes(FULL).value() - 0.12 * 0.217 * RATED * RATED).abs() < 1e-6);
    assert_eq!(bar.strike(3, Meters::new(0.10), FULL), Some(Struck::Sheared));
    assert!(bar.leaves(3, at(12.0), FULL) >= 1.0 && bar.strike(3, Meters::new(0.06), FULL).is_none());
    // Slow enough, the knife takes it.
    assert_eq!(bar.strike(4, Meters::new(0.06), RadiansPerSecond::new(0.5 * RATED)), Some(Struck::Nicked));
}
