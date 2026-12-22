//! The tail lift at work.

use kn_units::{Kilograms, Seconds};

use super::TailLift;

const TONNE: f64 = 850.0;

/// Up from the road with `load`: how long it took to a metre, s, and it.
fn up(mut t: TailLift, most: f64) -> (Option<f64>, TailLift) {
    let from = t.reading().time;
    t.press(1.0);
    while t.reading().platform.0 < 1.0 && t.reading().time < from + most {
        t.run(0.05);
    }
    let took = t.reading().time - from;
    println!("{took:.1} s: {:.2?}", t.reading());
    ((t.reading().platform.0 >= 1.0).then_some(took), t)
}

/// It lifts its load a metre in eight to fourteen seconds on 150 to 260 A, holds it, and lowers it as fast empty as loaded, its cushion setting it down.
#[test]
fn it_lifts_holds_and_sets_down() {
    let (took, mut t) = up(TailLift::new(TONNE, 1.0).unwrap(), 30.0);
    let r = t.reading();
    assert!((7.0..14.0).contains(&took.unwrap()) && (150.0..260.0).contains(&r.volts.2) && r.settled, "{r:?}");
    t.press(0.0);
    t.run(2.0);
    let held = t.reading().platform.0;
    t.run(20.0);
    assert!((t.reading().platform.0 - held).abs() < 5e-4, "{held} {:?}", t.reading());
    let down = |mut t: TailLift| {
        t.press(-1.0);
        t.run(3.0);
        let speed = -t.reading().platform.1;
        t.run(25.0);
        println!("down at {speed:.3} m/s, landed at {:.3}: {:.2?}", t.reading().landed, t.reading());
        (speed, t.reading().landed, t.reading().platform.0)
    };
    let (_, empty) = up(TailLift::new(0.0, 1.0).unwrap(), 30.0);
    let (loaded, soft, at) = down(t);
    let (light, _, _) = down(empty);
    assert!((loaded / light - 1.0).abs() < 0.12 && (0.05..0.2).contains(&loaded), "{loaded} {light}");
    assert!(soft < 0.5 * loaded && at < 0.01, "{soft} {at}");
}

/// Its old thin cable makes it slower by a fifth or more. A flat battery does not lift it at all, and a person at its hand pump does, in minutes.
#[test]
fn a_thin_cable_slows_it_and_a_flat_battery_wants_an_arm() {
    let (good, _) = up(TailLift::new(TONNE, 1.0).unwrap(), 30.0);
    let mut t = TailLift::new(TONNE, 1.0).unwrap();
    assert!(t.swap_cable());
    let (thin, _) = up(t, 60.0);
    assert!(thin.unwrap() > 1.2 * good.unwrap(), "{good:?} {thin:?}");
    let (flat, mut t) = up(TailLift::new(TONNE, 0.02).unwrap(), 20.0);
    assert!(flat.is_none());
    t.press(0.0);
    t.run(1.0);
    let from = (t.reading().time, t.reading().platform.0);
    assert!(t.pump());
    t.run(60.0);
    let r = t.reading();
    println!("by hand from {from:.2?}: {r:.2?}");
    assert!((0.2..0.9).contains(&(r.platform.0 - from.1)), "{r:?}");
}

/// Lift after lift without a rest opens its thermal switch, and half an hour closes it.
#[test]
fn it_overheats_without_a_rest() {
    let mut t = TailLift::new(TONNE, 1.0).unwrap();
    let mut lifts = 0;
    while !t.reading().motor.2 && lifts < 40 {
        t.press(1.0);
        t.run(12.0);
        t.press(-1.0);
        t.run(10.0);
        lifts += 1;
    }
    println!("{lifts} lifts: {:.2?}", t.reading());
    assert!((4..30).contains(&lifts));
    t.leave(Seconds::new(3_600.0));
    println!("rested: {:.2?}", t.reading());
    assert!(!t.reading().motor.2);
}

/// Left up under its load for a night in dirty oil it does not come down: silt holds its valve harder than its solenoid pushes. In clean oil it does.
#[test]
fn silt_locks_it_up_over_a_night() {
    let after = |dust: f64| {
        let (_, mut t) = up(TailLift::new(TONNE, 1.0).unwrap(), 30.0);
        t.spill(Kilograms::new(dust));
        t.leave(Seconds::new(3_600.0));
        let r = t.reading();
        t.press(-1.0);
        t.run(4.0);
        println!("{dust} kg: {:.2?} then {:.2?}", r, t.reading());
        (r.platform.0 - t.reading().platform.0, t.reading().valve)
    };
    let (clean, dirty) = (after(0.0), after(0.000_2));
    assert!(clean.0 > 0.2 && clean.1.0, "{clean:?}");
    assert!(dirty.0 < 0.01 && !dirty.1.0 && dirty.1.1 > 50.0, "{dirty:?}");
}
