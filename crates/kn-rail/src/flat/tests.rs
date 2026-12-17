//! The flat against its hand values.

use kn_units::{Meters, Radians};

use super::Flat;

/// An 80 mm flat on a 0.46 m wheel: depth `0.46 − √(0.46² − 0.04²)` = 1.74243 mm by hand, close to `L²/(8r)`, 1.7391 mm;
/// the dip is the depth at the middle and none past the ends; and the volume of a short segment `w L³/(12 r)` grows a
/// new flat to its chord `L` within 0.1 %.
#[test]
fn flat_geometry_and_growth() {
    let flat = Flat { radius: Meters::new(0.46), chord: Meters::new(0.08) };
    assert!((flat.depth().value() - 1.742_43e-3).abs() < 1e-8, "{flat:?}");
    assert!((flat.depth().value() - 0.08 * 0.08 / (8.0 * 0.46)).abs() < 0.005 * flat.depth().value());
    assert!((flat.dip(Radians::new(0.0)).value() - flat.depth().value()).abs() < 1e-12);
    assert!(flat.dip(Radians::new(0.1)).value().abs() < 1e-15);

    let mut grown = Flat { radius: Meters::new(0.46), chord: Meters::new(0.0) };
    let (l, w) = (0.03, 0.02);
    grown.wear(w * l * l * l / (12.0 * 0.46), Meters::new(w));
    assert!((grown.chord.value() - l).abs() < 1e-3 * l, "{grown:?}");
}
