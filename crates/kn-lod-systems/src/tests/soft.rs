//! Soft ground against hand calculations.

use super::*;

/// A clay at 38 % of moisture (Wong 2008, table 2.3).
fn clay() -> Soft {
    Soft {
        along: 0.0..500.0,
        sinkage: [0.5, 13_190.0, 692_150.0],
        cohesion: Pascals::new(4_140.0),
        friction: Radians::new(13.0_f64.to_radians()),
    }
}

/// The 15 t truck on six wheels of 0.3 by 1.0 m, 24.5 kN each: `k` = 736 kPa/m^½, so it sinks `3 W / (b (3 − n) k √D)` = 133 mm (its exponent is 1), its ruts hold it back
/// with `2 b k z^1.5 / 1.5` = 14.3 kN, and its four driven wheels push with `4 (b √(D z) c + W tan φ)` = 24.4 kN.
#[test]
fn a_truck_sinks_in_wet_clay() {
    let heavy = vehicle(true);
    let gives = clay().under(&heavy.treads.unwrap(), 15_000.0 * G);
    assert!((gives.sinks.value() - 0.1332).abs() < 0.001, "{gives:?}");
    assert!((gives.holds / 14.3e3 - 1.0).abs() < 0.01 && (gives.pushes / 24.4e3 - 1.0).abs() < 0.01, "{gives:?}");
}

/// On the level that leaves it 10 kN to go on with and it crosses the field, slower. Up one in ten, 14.6 kN more, it stops on the field and stays; the same hill's road it climbs. The pickup
/// behind it stops too, and on two driven wheels cannot start again.
#[test]
fn a_far_truck_bogs_where_a_near_one_would() {
    let hill = |rise: f64| {
        let marks: Vec<Meters> = (0..100).map(|k| Meters::new(100.0 * rise * f64::from(k.min(100 - k)))).collect();
        Ring::new(Meters::new(100.0), &marks).unwrap()
    };
    let goes = |rise: f64, wet: bool| {
        let mut w = world(hill(rise));
        w.add(agent(0, (1, 0), 0.0, 8.0, 60.0)).unwrap();
        w.add(agent(1, (0, 0), 9_900.0, 8.0, 60.0)).unwrap();
        if wet {
            w.soften(0, vec![clay()]);
        }
        (1..=120 * 240).for_each(|now| w.tick(now));
        println!("{rise} {wet}: {:?} {:?}", w.agents()[0].at, w.agents()[1].at);
        (w.agents()[0], w.agents()[1])
    };
    let ((level, _), (dry, _), (stuck, behind)) = (goes(0.0, true), goes(0.1, false), goes(0.1, true));
    assert!(level.stranded == Stranded::No && level.odometer.value() > 600.0, "{level:?}");
    assert!(dry.stranded == Stranded::No && dry.odometer.value() > 600.0, "{dry:?}");
    assert!(stuck.stranded == Stranded::Bogged && stuck.at.value() < 130.0 && stuck.speed.value() == 0.0, "{stuck:?}");
    assert!(behind.speed.value() == 0.0 && behind.at.value() < stuck.at.value(), "{behind:?}");
}
