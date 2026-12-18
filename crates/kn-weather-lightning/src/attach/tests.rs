//! WTH-15a: a 40 m mast 25 m from a 10 m shed, strokes of 10, 31 and 100 kA coming down over the shed. By hand
//! r_s = 10 I^0.65 = 44.668, 93.193 and 199.53 m (the design's 44.7, 93.2 and 199.5 within 0.5 %); the sphere touches
//! the mast with its centre at 40 + √(r_s² − 25²) = 77.02, 129.78 and 237.95 m, above the shed's 54.67, 103.19 and
//! 209.53 m, so the mast takes every stroke and shields the shed.

use kn_units::{Amps, Meters};

use super::{Attachment, Target, TargetKind, attach};
use crate::storm::Stroke;

fn target(id: u32, kind: TargetKind, east: f64, top: f64) -> Target {
    Target { id, kind, east: Meters::new(east), north: Meters::new(0.0), top: Meters::new(top) }
}

#[test]
fn wth_15a_the_mast_shields_the_shed() {
    let shed = target(2, TargetKind::Building, 0.0, 10.0);
    let mast = target(1, TargetKind::Mast, 25.0, 40.0);
    for (kilo, radius) in [(10.0, 44.7), (31.0, 93.2), (100.0, 199.5)] {
        let stroke = Stroke { peak: Amps::new(kilo * 1000.0), positive: false };
        let r = stroke.striking_distance();
        assert!((r.value() - radius).abs() / radius < 0.005, "{kilo} kA: {}", r.value());
        let landed = attach(r, Meters::new(0.0), Meters::new(0.0), Meters::new(0.0), &[shed, mast]);
        assert_eq!(landed, Attachment::Target(1), "{kilo} kA");
        let alone = attach(r, Meters::new(0.0), Meters::new(0.0), Meters::new(0.0), &[shed]);
        assert_eq!(alone, Attachment::Target(0), "{kilo} kA");
    }
}

/// Far from anything tall the stroke goes to the ground; two equal masts the same distance away go by number.
#[test]
fn open_ground_and_ties() {
    let r = Meters::new(50.0);
    let far = target(1, TargetKind::Mast, 80.0, 30.0);
    assert_eq!(attach(r, Meters::new(0.0), Meters::new(0.0), Meters::new(0.0), &[far]), Attachment::Ground);
    let west = target(9, TargetKind::Mast, -20.0, 30.0);
    let east = target(4, TargetKind::Mast, 20.0, 30.0);
    assert_eq!(attach(r, Meters::new(0.0), Meters::new(0.0), Meters::new(0.0), &[west, east]), Attachment::Target(1));
}
