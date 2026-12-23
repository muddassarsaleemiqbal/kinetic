//! Bench 3's starts against AC-04 to AC-07 and EM-02: each method's first current against its hand figure, a run up
//! to AC-04's full-load point, and single-phasing tripping the relay.

use super::{Insulation, Method, Model, MotorStart, Run};

/// `true` if `got` is within `tolerance` (a fraction) of `want`.
fn close(got: f64, want: f64, tolerance: f64) -> bool {
    (got - want).abs() <= tolerance * want.abs()
}

/// Each method from rest on the fan, its line current against the hand figure at standstill. Direct on line and in
/// star the first three steps' largest, with no flux yet in the rotor: `V / |R₁ + j (X₁ + X_m X₂' / (X_m + X₂'))|` =
/// 134.96 A and a third of it (1 %: the flux has begun to grow). The soft starter fires from its second step and finds
/// the motor's impedance by the last step's, so its current rings with the flux for some 40 ms; its mean over the 50 ms
/// after that is half the locked rotor's 128.79 A (2 %: the rotor has begun to turn). Then each runs up within 12 s and
/// settles at AC-04's full-load point (22.05 A within 2 %, `s` = 0.028 times its warm cage's resistance within 1 %), the relay
/// never tripping.
#[test]
fn every_method_starts_the_motor_and_settles_at_full_load() {
    for (method, first) in [
        (Method::Direct, Some(134.957)),
        (Method::StarDelta, Some(134.957 / 3.0)),
        (Method::Soft, None),
        (Method::Drive, None),
    ] {
        let mut b = MotorStart::new(method, Model::Textbook).unwrap();
        b.run(0.5);
        assert_eq!(b.reading().run, Run::Stopped);
        b.start();
        let amps: Vec<f64> = (0..24)
            .map(|_| {
                b.step();
                b.reading().amps
            })
            .collect();
        if let Some(want) = first {
            let most = amps[..3].iter().fold(0.0_f64, |a, i| a.max(*i));
            assert!(close(most, want, 0.01), "{}: {most} A at standstill, want {want}", method.name());
        }
        if method == Method::Soft {
            let mean = amps[12..].iter().sum::<f64>() / 12.0;
            assert!(close(mean, 128.789 / 2.0, 0.02), "{mean} A at half voltage");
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
        // Its slip rises with its cage's resistance, warm from the start (aluminium, 0.004 a kelvin).
        let warm = 1.0 + 0.004 * (b.heat().heat().rotor().to_celsius() - 20.0);
        assert!(close(r.slip, 0.028 * warm, 0.01), "{}: slip {}, {warm} times", method.name(), r.slip);
        assert!(close(r.amps, 22.052, 0.02), "{}: {} A", method.name(), r.amps);
        assert!(r.relay < 1.0);
    }
}

/// The VFD starts with the least current: its peak motor current stays under 1.5 times full load (the others draw
/// their locked-rotor share at once), and it is up as its ramp ends.
#[test]
fn the_vfd_starts_on_little_more_than_full_load_current() {
    let mut b = MotorStart::new(Method::Drive, Model::Textbook).unwrap();
    b.start();
    b.run(12.0);
    let r = b.reading();
    assert!(r.peak < 1.5 * 22.05, "peak {} A", r.peak);
    let up = r.started.unwrap_or(f64::INFINITY);
    assert!((4.5..6.5).contains(&up), "up in {up} s");
    // Off the supply it draws its power at its rectifier's 0.95 and 31 % of harmonics, whatever the motor's own factor.
    let want = r.line / (3.0_f64.sqrt() * 400.0 * 0.95) * 1.047;
    assert!(close(r.line_amps, want, 1e-3), "{} A off the line, want {want}", r.line_amps);
    assert!(r.line > 0.0 && r.line < 1.1 * 82.367 * r.rpm * core::f64::consts::PI / 30.0 / 0.85, "{} W", r.line);
}

/// The VFD's ramp starts at 0.5 Hz, where the motor's time constant on its synchronous speed, 1.57 rad/s, is about 2 ms,
/// half a step: from standstill it comes to that speed and turns no faster than the field by more than a fan's drag can
/// tell, never backwards, and brakes on nothing (§545; one linear step overshot to −300 rpm and back).
#[test]
fn the_vfd_starts_from_half_a_hertz_without_overshoot() {
    let mut b = MotorStart::new(Method::Drive, Model::Textbook).unwrap();
    b.start();
    let mut last = 0.0;
    for step in 0..240 {
        b.step();
        let r = b.reading();
        let field = 60.0 * r.hertz / 2.0;
        assert!(r.rpm >= last - 0.2 && r.rpm < field * 1.02, "step {step}: {} rpm in a field at {field}", r.rpm);
        assert!(r.torque > -2.0, "step {step}: {} N·m", r.torque);
        last = r.rpm;
    }
    // A second in, at 10 Hz, it follows the field.
    assert!(last > 0.95 * 300.0, "{last} rpm");
}

/// EM-02 on the bench: started direct on line and run a minute, then a phase lost; the motor runs on single-phased,
/// drawing more than the relay's pickup, and the relay trips within ten minutes. The VFD refuses the fault.
#[test]
fn a_lost_phase_trips_the_relay() {
    let mut b = MotorStart::new(Method::Direct, Model::Textbook).unwrap();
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
    assert!(!MotorStart::new(Method::Drive, Model::Textbook).unwrap().lose_phase());
}

/// A jammed shaft: the relay takes the motor off the line before its winding is past its insulation, from cold and again at
/// once from the heat that left; with the relay taken away the winding burns through to the frame, the fuses clear the short,
/// and it does not start again.
#[test]
fn a_jammed_motor_is_saved_by_its_relay_and_burns_out_without_it() {
    let stall = |relay: bool| {
        let mut b = MotorStart::new(Method::Direct, Model::Textbook).unwrap();
        if !relay {
            b.block_relay();
        }
        b.jam();
        b.start();
        let mut hottest = 0.0_f64;
        while b.reading().run == Run::Starting && b.reading().time < 60.0 {
            b.step();
            hottest = hottest.max(b.reading().winding);
        }
        (b, hottest)
    };
    let (saved, hottest) = stall(true);
    println!("tripped after {:.1} s, winding at {hottest:.0} °C", saved.reading().time);
    assert!(saved.reading().run == Run::Tripped && hottest < 155.0, "{:?}", saved.reading());
    let (mut burnt, _) = stall(false);
    println!("burnt after {:.1} s, {:?}", burnt.reading().time, burnt.reading());
    assert_eq!(burnt.reading().run, Run::Burnt);
    burnt.jam();
    burnt.run(1.0);
    assert!(burnt.reading().amps < 1e-3 && burnt.reading().peak > 1_000.0, "{:?}", burnt.reading());
    burnt.start();
    burnt.run(1.0);
    assert!(burnt.reading().run == Run::Burnt && burnt.reading().amps < 1e-3, "{:?}", burnt.reading());
}

/// Behind the VFD at 50 Hz the fan's motor turns its slip under 1,500 rpm; with its slip made up it turns at 1,500 within a
/// few rpm, and the fan takes the more for it.
#[test]
fn a_drive_makes_up_the_motors_slip() {
    let speed = |made_up: bool| {
        let mut b = MotorStart::new(Method::Drive, Model::Textbook).unwrap();
        assert!(!made_up || b.compensate() == Some(true));
        b.start();
        b.run(15.0);
        (b.reading().rpm, b.reading().hertz)
    };
    let ((bare, _), (up, hertz)) = (speed(false), speed(true));
    println!("{bare:.1} rpm, made up {up:.1} rpm at {hertz:.2} Hz");
    assert!((1_450.0..1_465.0).contains(&bare) && (up - 1_500.0).abs() < 4.0 && (51.2..51.8).contains(&hertz));
    assert!(MotorStart::new(Method::Direct, Model::Textbook).unwrap().compensate().is_none());
}

/// Each start stops and starts again. Off the line the motor's current is gone at once; the soft starter's comes down its ramp,
/// so the fan is let down more slowly than it coasts.
#[test]
fn a_motor_stops_and_starts_again() {
    for method in Method::ALL {
        let mut b = MotorStart::new(method, Model::Textbook).unwrap();
        b.start();
        b.run(12.0);
        assert_eq!(b.reading().run, Run::Running, "{}", method.name());
        b.stop();
        b.run(1.0);
        let r = b.reading();
        assert_eq!((r.run, r.amps > 1.0), (Run::Stopped, method == Method::Soft), "{}: {} A", method.name(), r.amps);
        b.run(6.0);
        assert!(b.reading().amps < 1e-2, "{}: {} A", method.name(), b.reading().amps);
        b.start();
        b.run(12.0);
        assert_eq!(b.reading().run, Run::Running, "{} again", method.name());
    }
}

/// A shaft jammed behind the VFD: where the line would push five times its full-load current into the motor for good, the
/// drive takes its frequency down and holds it near half as much again, trips on its overload within three minutes, and the
/// winding is never past its insulation; freed and started again it runs. With its overload trip off, the held current
/// burns the motor in the end.
#[test]
fn a_drive_holds_a_jammed_motor_to_its_current_limit_and_trips() {
    let mut b = MotorStart::new(Method::Drive, Model::Textbook).unwrap();
    b.start();
    b.run(60.0);
    assert!(b.reading().run == Run::Running && !b.reading().limiting, "{:?}", b.reading());
    b.jam();
    let jammed = b.reading().time;
    b.run(1.0);
    let held = b.reading();
    println!("held: {held:?}");
    assert!(held.limiting && held.amps < 1.7 * 22.05 && held.hertz < 10.0);
    while b.reading().run != Run::Tripped && b.reading().time < jammed + 200.0 {
        b.step();
    }
    let r = b.reading();
    println!("tripped {:.0} s after it jammed, winding at {:.0} °C", r.time - jammed, r.winding);
    assert!(r.run == Run::Tripped && r.insulation != Insulation::Failed, "{r:?}");
    b.run(1.0);
    assert!(b.reading().amps < 1e-3);
    b.jam();
    b.start();
    b.run(10.0);
    assert_eq!(b.reading().run, Run::Running);
}

/// The catalogue's motor of the same 15 kW, direct on line on the same bench: 7 to 8 times its rated current as it starts, up in a
/// tenth of a second and then at its plate's speed, current and power, its winding under class B's rise.
#[test]
fn a_catalogue_motor_runs_as_its_plate_says() {
    let mut b = MotorStart::new(Method::Direct, Model::Catalogue).unwrap();
    b.start();
    b.run(3.0);
    let r = b.reading();
    println!("{r:.4?}");
    assert_eq!(r.run, Run::Running);
    assert!(r.started.unwrap() < 0.6 && r.peak > 6.5 * 28.7, "{r:?}");
    // Cold, its cage slips less than warm.
    assert!((1_477.0..1_483.0).contains(&r.rpm), "{r:?}");
    b.run(3.0 * 3_600.0);
    let r = b.reading();
    println!("{r:.4?}");
    assert!((r.rpm - 1_477.0).abs() < 2.5 && (r.amps / 28.67 - 1.0).abs() < 0.02, "{r:?}");
    assert!(
        (r.line / (15e3 / 0.921) - 1.0).abs() < 0.01 && r.winding < 105.0 && r.insulation == Insulation::Normal,
        "{r:?}"
    );
}

/// Every way of starting it starts the catalogue's motor too.
#[test]
fn every_method_starts_the_catalogue_motor() {
    for method in Method::ALL {
        let mut b = MotorStart::new(method, Model::Catalogue).unwrap();
        b.start();
        b.run(9.0);
        let r = b.reading();
        println!("{}: {r:.3?}", method.name());
        assert_eq!(r.run, Run::Running, "{}", method.name());
    }
}

/// Full of dust a soft starter's bypass does not close, so its thyristors carry the motor for good, on a sink that no longer cools: they trip it within some minutes, and it will not
/// start again before they have cooled. Clean, they are at rest once it runs.
#[test]
fn a_soft_starter_whose_bypass_stays_open_trips() {
    let run = |dusty: bool| {
        let mut b = MotorStart::new(Method::Soft, Model::Textbook).unwrap();
        if dusty {
            assert_eq!(b.clog(), Some(true));
        }
        b.start();
        for n in 1..=100 {
            b.run(30.0);
            let r = b.reading();
            if n % 4 == 0 || r.run == Run::Tripped {
                println!("dusty {dusty}, {:.0} s: {:?} {:.0} rpm, {:.0?} °C", r.time, r.run, r.rpm, r.devices);
            }
            if r.run == Run::Tripped {
                b.start();
                assert!(!b.started());
                b.clog();
                b.run(600.0);
                b.start();
                b.run(10.0);
                assert_eq!(b.reading().run, Run::Running);
                return Some(n);
            }
        }
        assert!(b.reading().devices.unwrap().0 < 25.0);
        None
    };
    assert!(run(true).is_some_and(|n| n > 4));
    assert_eq!(run(false), None);
}

/// With dust in its fins a drive at full load warms past where its transistors are held: it lets the motor have less, so it turns slower, and by its trip at the latest it has
/// stopped. The heat by hand: its loss at the rated current through both resistances.
#[test]
fn a_drive_full_of_dust_holds_its_motor_back() {
    let run = |dusty: bool| {
        let mut b = MotorStart::new(Method::Drive, Model::Textbook).unwrap();
        if dusty {
            assert_eq!(b.clog(), Some(true));
        }
        b.start();
        let mut least = f64::MAX;
        for _ in 0..30 {
            b.run(60.0);
            let r = b.reading();
            least = if r.time > 100.0 { least.min(r.rpm) } else { least };
            println!(
                "dusty {dusty}: {:.0} s {:?} {:.0} rpm {:.1} A, {:.0?} °C, held {}",
                r.time, r.run, r.rpm, r.amps, r.devices, r.limiting
            );
        }
        (b.reading(), least)
    };
    let ((clean, ran), (dusty, slowed)) = (run(false), run(true));
    let (devices, _) = clean.devices.unwrap();
    assert!(ran > 1_300.0 && devices < 110.0, "{clean:?}");
    assert!(slowed < 0.9 * ran && dusty.devices.unwrap().0 <= 150.0 + 1.0, "{dusty:?}");
}

/// A phase of its cable on the motor's frame. Earthed, that is 230 V over 0.4 Ω, 575 A, and the release has it stopped in the step it comes. Unearthed, the motor runs on as if nothing had
/// happened, its star point risen to 230 V and called out; the second phase to touch is 400 V over twice 0.4 Ω, 500 A, and stops it.
#[test]
fn an_unearthed_supply_runs_on_with_one_phase_on_the_frame() {
    let run = |earthed: bool| {
        let mut m = MotorStart::new(Method::Direct, Model::ALL[0]).unwrap();
        if !earthed {
            assert_eq!(m.earth(), Some(false));
        }
        m.start();
        m.run(8.0);
        assert_eq!(m.reading().run, Run::Running, "{:?}", m.reading());
        let before = m.reading();
        assert!(before.earth.unwrap().star.0 < 1.0, "{before:?}");
        assert_eq!(m.chafe(), Some(1));
        m.run(0.5);
        (before, m)
    };
    let (_, stopped) = run(true);
    assert_eq!(stopped.reading().run, Run::Tripped);
    let (before, mut m) = run(false);
    let after = m.reading();
    let (star, called) = after.earth.unwrap().star;
    println!("{:.2} A before and {:.2} after, star point at {star:.1} V", before.amps, after.amps);
    assert!(after.run == Run::Running && (after.amps / before.amps - 1.0).abs() < 0.02 && called);
    assert!((star / (400.0 / 3.0_f64.sqrt()) - 1.0).abs() < 0.01);
    assert_eq!(m.chafe(), Some(2));
    m.run(0.1);
    assert_eq!(m.reading().run, Run::Tripped);
    assert_eq!(m.chafe(), Some(0));
}
