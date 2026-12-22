//! The flat against its hand values.

use kn_units::{Meters, MetersPerSecond, MetersPerSecondSquared, Radians};

use super::Flat;

/// An 80 mm flat on a 0.46 m wheel: depth `0.46 − √(0.46² − 0.04²)` = 1.74243 mm by hand, close to `L²/(8r)`, 1.7391 mm;
/// and the volume of a short segment `w L³/(12 r)` grows a
/// new flat to its chord `L` within 0.1 %.
#[test]
fn flat_geometry_and_growth() {
    let flat = Flat { radius: Meters::new(0.46), chord: Meters::new(0.08) };
    assert!((flat.depth().value() - 1.742_43e-3).abs() < 1e-8, "{flat:?}");
    assert!((flat.depth().value() - 0.08 * 0.08 / (8.0 * 0.46)).abs() < 0.005 * flat.depth().value());

    let mut grown = Flat { radius: Meters::new(0.46), chord: Meters::new(0.0) };
    let (l, w) = (0.03, 0.02);
    grown.wear(w * l * l * l / (12.0 * 0.46), Meters::new(w));
    assert!((grown.chord.value() - l).abs() < 1e-3 * l, "{grown:?}");
}

/// Rolling over the 80 mm flat, the axle sinks the flat's depth at its middle and `(h − θ)²r/2` beside it, bearing
/// `r (h − θ)` behind; the lead is the sink's slope, so the height given up is the work of turning; a sweep's mean is
/// the integral's, and nothing is left of it past the ends.
#[test]
fn wheel_stands_on_its_flats_ends() {
    let flat = Flat { radius: Meters::new(0.46), chord: Meters::new(0.08) };
    let half = libm::asin(0.04 / 0.46);
    let at = |t: f64| flat.stand(Radians::new(t - 1e-6), Radians::new(t + 1e-6));
    assert!((at(0.0).sink.value() - flat.depth().value()).abs() < 1e-7, "{:?}", at(0.0));
    assert!(at(0.0).lead.value().abs() < 1e-7);
    let aside = at(0.05);
    let hand = 0.46 * (1.0 - libm::cos(half - 0.05));
    assert!((aside.sink.value() - hand).abs() < 1e-9, "{aside:?} against {hand}");
    assert!((aside.lead.value() + 0.46 * libm::sin(half - 0.05)).abs() < 1e-7, "{aside:?}");
    assert!((at(-0.05).lead.value() + aside.lead.value()).abs() < 1e-9);
    // The whole flat in one sweep of 0.4 rad: ∫ r (1 − cos u) du over both halves, `2 r (h − sin h)`.
    let whole = flat.stand(Radians::new(0.2), Radians::new(-0.2));
    assert!((whole.sink.value() - 2.0 * 0.46 * (half - libm::sin(half)) / 0.4).abs() < 1e-12, "{whole:?}");
    assert!(whole.lead.value().abs() < 1e-15);
    assert_eq!(flat.stand(Radians::new(0.1), Radians::new(0.3)).sink.value(), 0.0);
}

/// The blow grows with the speed until the wheel flies, `√(a r)`, and is `V_c L / r` past it. Pressed at 150 m/s²,
/// 98 kN on 650 kg, that speed is 8.3 m/s: the 30 km/h past which Wu and Thompson (2002) find contact lost.
#[test]
fn blow_levels_off_where_the_wheel_flies() {
    let flat = Flat { radius: Meters::new(0.46), chord: Meters::new(0.08) };
    let blow = |v: f64| flat.blow(MetersPerSecond::new(v), MetersPerSecondSquared::new(150.0)).value();
    assert!((blow(4.0) - 4.0 * 0.08 / 0.46).abs() < 1e-12);
    let flies = libm::sqrt(150.0 * 0.46);
    assert!((flies * 3.6 - 30.0).abs() < 1.0);
    assert!((blow(20.0) - flies * 0.08 / 0.46).abs() < 1e-12);
    assert_eq!(blow(20.0).to_bits(), blow(40.0).to_bits());
}
