//! The hoist at work.

use super::{G, Hoist};

const RATED: f64 = 2_500.0;

/// With its load lifted for `seconds`.
fn lifted(seconds: f64) -> Hoist {
    let mut h = Hoist::new(RATED).unwrap();
    h.press(1.0);
    h.run(seconds);
    h
}

/// It lifts its rated load at 0.2 m/s on 5 to 6 kW from the line, its link at a rectifier's 1.35 times the line, and stops and holds it.
#[test]
fn it_lifts_and_holds() {
    let mut h = lifted(8.0);
    let r = h.reading();
    println!("lifting {r:.2?}");
    assert!((r.load.1 - 0.2).abs() < 0.012 && (5.0..6.5).contains(&r.power) && r.link.0 < 545.0 && r.link.2 <= 0.0);
    assert!((r.rope.0 - 1e-3 * RATED * G).abs() < 0.3, "{r:?}");
    h.press(0.0);
    h.run(4.0);
    let (held, _) = h.reading().load;
    h.run(10.0);
    let r = h.reading();
    println!("held {r:.2?}");
    assert!(r.braked && (r.load.0 - held).abs() < 1e-4 && r.power.abs() < 1e-9);
}

/// Lowering, the motor gives back most of what the load loses, and the resistor burns all of it, its link between 720 and 760 V.
#[test]
fn it_burns_what_it_lowers() {
    let mut h = lifted(16.0);
    h.press(-1.0);
    h.run(6.0);
    let r = h.reading();
    println!("lowering {r:.2?}");
    let gives = 1e-3 * RATED * G * -r.load.1;
    assert!((r.load.1 + 0.2).abs() < 0.012 && r.power < -0.7 * gives && r.power > -gives);
    assert!((720.0..760.0).contains(&r.link.0) && (r.link.2 + 0.97 * r.power).abs() < 0.1 && r.link.1 <= 0.0, "{r:?}");
    h.run(14.0);
    let r = h.reading();
    println!("down {r:.2?}");
    assert!(r.load.0 <= 0.0 && r.landed < 0.25);
}

/// Without its resistor the drive trips as it lowers; its brake drops in and holds the load within some centimetres. With oil on that brake it
/// runs away to the floor.
#[test]
fn without_its_resistor_it_trips_and_its_brake_is_all_there_is() {
    let trip = |oily: bool| {
        let mut h = lifted(16.0);
        assert!(h.burn() && (!oily || h.oil()));
        h.press(-1.0);
        let mut after = 0.0;
        while !h.reading().tripped && after < 10.0 {
            h.run(0.05);
            after += 0.05;
        }
        let at = h.reading();
        h.run(6.0);
        println!("oily {oily}: tripped after {after:.2} s at {at:.2?}, then {:.2?}", h.reading());
        (after, at, h.reading())
    };
    let (after, at, then) = trip(false);
    assert!(at.tripped && after < 4.0 && then.braked && then.load.0 > at.load.0 - 0.2, "{after} {at:?} {then:?}");
    let (_, at, then) = trip(true);
    assert!(at.tripped && then.load.0 <= 0.0 && then.landed > 1.0, "{then:?}");
}
