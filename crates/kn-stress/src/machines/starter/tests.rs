//! Bench 3's starts against AC-04 to AC-07 and EM-02: each method's first current against its hand figure, a run up
//! to AC-04's full-load point, and single-phasing tripping the relay.

use super::{Method, MotorStart, Run};

/// `true` if `got` is within `tolerance` (a fraction) of `want`.
fn close(got: f64, want: f64, tolerance: f64) -> bool {
    (got - want).abs() <= tolerance * want.abs()
}

/// Each method from rest on the fan: its largest line current over the first three steps (the soft starter's
/// thyristors fire from its second) against the hand figure at standstill (DOL's locked-rotor 128.79 A; a third in
/// star; half at the soft starter's half voltage; AC-04 to AC-06, 1 %: the rotor has begun to turn), then run up within
/// 12 s and settled at AC-04's full-load point (22.05 A at `s` = 0.028, 0.5 %), the relay never tripping.
#[test]
fn every_method_starts_the_motor_and_settles_at_full_load() {
    for (method, first) in [
        (Method::Direct, Some(128.789)),
        (Method::StarDelta, Some(128.789 / 3.0)),
        (Method::Soft, Some(128.789 / 2.0)),
        (Method::Drive, None),
    ] {
        let mut b = MotorStart::new(method);
        b.run(0.5);
        assert_eq!(b.reading().run, Run::Stopped);
        b.start();
        let mut most = 0.0_f64;
        for _ in 0..3 {
            b.step();
            most = most.max(b.reading().amps);
        }
        if let Some(want) = first {
            assert!(close(most, want, 0.01), "{}: {most} A at standstill, want {want}", method.name());
        }
        b.run(12.0);
        let r = b.reading();
        println!(
            "{}: up in {:.2} s, peak {:.1} A, then {:.2} A at s = {:.4}, relay at {:.0} %",
            method.name(),
            r.started.unwrap_or(f64::NAN),
            r.peak,
            r.amps,
            r.slip,
            100.0 * r.relay
        );
        assert_eq!(r.run, Run::Running, "{}", method.name());
        assert!(close(r.slip, 0.028, 0.005), "{}: slip {}", method.name(), r.slip);
        assert!(close(r.amps, 22.052, 0.005), "{}: {} A", method.name(), r.amps);
        assert!(r.relay < 1.0);
    }
}

/// The VFD starts with the least current: its peak motor current stays under 1.5 times full load (the others draw
/// their locked-rotor share at once), and it is up as its ramp ends.
#[test]
fn the_vfd_starts_on_little_more_than_full_load_current() {
    let mut b = MotorStart::new(Method::Drive);
    b.start();
    b.run(12.0);
    let r = b.reading();
    assert!(r.peak < 1.5 * 22.05, "peak {} A", r.peak);
    let up = r.started.unwrap_or(f64::INFINITY);
    assert!((4.5..6.5).contains(&up), "up in {up} s");
    assert!(r.line > 0.0 && r.line < 1.1 * 82.367 * r.rpm * core::f64::consts::PI / 30.0 / 0.85, "{} W", r.line);
}

/// EM-02 on the bench: started direct on line and run a minute, then a phase lost; the motor runs on single-phased,
/// drawing more than the relay's pickup, and the relay trips within ten minutes. The VFD refuses the fault.
#[test]
fn a_lost_phase_trips_the_relay() {
    let mut b = MotorStart::new(Method::Direct);
    b.start();
    b.run(60.0);
    assert!(b.lose_phase());
    let mut t = 0.0;
    let mut single = 0.0;
    while b.reading().run != Run::Tripped && t < 600.0 {
        b.run(1.0);
        t += 1.0;
        if t == 5.0 {
            single = b.reading().amps;
            assert!(single > 1.12 * 22.05, "{single} A single-phased");
        }
    }
    println!("single-phased at {single:.1} A: tripped {t:.0} s after the loss");
    assert_eq!(b.reading().run, Run::Tripped, "not tripped after {t} s");
    assert!(b.reading().amps < 1e-3, "the relay opened every pole");
    assert!(!MotorStart::new(Method::Drive).lose_phase());
}
