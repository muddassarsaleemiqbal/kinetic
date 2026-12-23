//! DT-07 behind MECH-05's engine (plan 1.19): the soft start, the shear bolt, the run-down.

use super::*;

/// The engine's rated speed, rpm.
const RATED: f64 = 2000.0;

/// Runs `seconds`, returning the engine's least speed, rpm.
fn least(p: &mut PtoRig, seconds: f64) -> f64 {
    let mut least = f64::INFINITY;
    let end = p.reading().time + seconds;
    while p.reading().time < end - 0.5 * PtoRig::dt() {
        p.step();
        least = least.min(p.reading().engine_rpm);
    }
    least
}

/// A rig run 1 s idle (plus `offset`), engaged and run `seconds`: the engine's least speed after engaging.
fn started(offset: f64, seconds: f64) -> (PtoRig, f64) {
    let mut p = PtoRig::new().unwrap();
    p.run(1.0 + offset);
    p.toggle();
    let least = least(&mut p, seconds);
    (p, least)
}

/// The soft start, engaged at twelve moments across the engine's firing cycle (each 11 ms later): the clutch locks,
/// the bolt holds, the engine stays above 95 % of rated and the rotor turns at 540 rpm or more.
#[test]
fn dt07_with_an_engine_the_soft_start_brings_the_baler_up() {
    let mut peaks = Vec::new();
    for k in 0..12 {
        let (p, least) = started(f64::from(k) * 0.011, 10.0);
        let r = p.reading();
        eprintln!(
            "engaged +{:.3} s: bolt peak {:.0} N·m; engine least {least:.0} rpm, end {:.0} rpm {:.0} N·m; rotor {:.1} rpm",
            f64::from(k) * 0.011,
            r.bolt_peak,
            r.engine_rpm,
            r.engine_torque,
            r.rotor_rpm
        );
        assert!(r.engaged && r.locked, "the clutch locks");
        assert!(!r.sheared, "the soft start keeps the bolt ({:.0} N·m)", r.bolt_peak);
        assert!(least > 0.95 * RATED, "the engine sagged to {least} rpm");
        assert!(r.rotor_rpm >= 540.0, "the rotor turns at {} rpm", r.rotor_rpm);
        assert!((r.rotor_rpm / r.stub_rpm - 1.0).abs() < 1e-2, "the rotor turns with the stub ({} rpm)", r.stub_rpm);
        peaks.push(r.bolt_peak);
    }
    let most = peaks.iter().fold(0.0_f64, |a, &b| a.max(b));
    eprintln!("the bolt's highest peak on a soft start: {most:.0} N·m of 1,500");
}

/// With the baler running, the rotor jams: the bolt shears within 1 % of its 1,500 N·m and the engine stays governed.
#[test]
fn dt07_with_an_engine_the_shear_bolt_lets_go_at_its_rating() {
    let (mut p, _) = started(0.0, 10.0);
    p.jam();
    let least = least(&mut p, 1.0);
    let r = p.reading();
    eprintln!(
        "jammed: bolt peak {:.2} N·m, sheared {}; engine least {least:.0} rpm; rotor {:.2e}",
        r.bolt_peak, r.sheared, r.rotor_rpm
    );
    assert!(r.sheared, "the bolt shears");
    assert!((r.bolt_peak / 1500.0 - 1.0).abs() < 1e-2, "peak {}", r.bolt_peak);
    assert!(least > 0.95 * RATED, "the engine sagged to {least} rpm");
    assert!(r.rotor_rpm.abs() < 1e-6, "the rotor is stopped");
    assert!(r.locked, "the PTO clutch held");
}

/// Braked, the stub stops within a second while the rotor overruns its clutch, running down on its own drag:
/// `ω(t) ≈ ω₀ e^(−c t / J)` (to 1 % over 2 s; the step's implicit drag differs by far less).
#[test]
fn dt07_with_an_engine_the_rotor_coasts_when_the_pto_brakes() {
    let (mut p, _) = started(0.0, 10.0);
    let w0 = p.reading().rotor_rpm;
    p.toggle();
    let mut stopped = None;
    for n in 1..=480_u32 {
        p.step();
        let r = p.reading();
        assert!(!r.driving, "the overrunning clutch carried the drive");
        if stopped.is_none() && r.stub_rpm.abs() < 1e-3 {
            stopped = Some(f64::from(n) * PtoRig::dt());
        }
    }
    let r = p.reading();
    let want = w0 * libm::exp(-ROTOR.1 * 2.0 / ROTOR.0);
    eprintln!("braked: stub stopped after {stopped:?} s; rotor {:.2} rpm against {want:.2}", r.rotor_rpm);
    assert!(stopped.is_some_and(|t| t < 1.0), "the brake stops the stub");
    assert!((r.rotor_rpm / want - 1.0).abs() < 1e-2, "rotor {} against {want}", r.rotor_rpm);
}

/// With `limiter` in the bolt's place, the baler running at speed.
fn running(limiter: Limiter, rusted: bool) -> PtoRig {
    let mut p = PtoRig::with(limiter).unwrap();
    assert_eq!(rusted && p.winter(), rusted);
    p.run(1.0);
    p.toggle();
    p.run(12.0);
    let r = p.reading();
    assert!(r.locked && r.rotor_rpm > 540.0 && r.shaft.is_some_and(|s| !s.1), "{r:?}");
    p
}

/// A jam slips the slip clutch at its 1,500 N·m and spares the shaft; two seconds of it and it is warm, left at it it
/// burns: its plates pass 250 °C inside a quarter of a minute and it holds less, and less for good once cool.
#[test]
fn a_slip_clutch_saves_the_shaft_and_burns_if_left_to_slip() {
    let mut p = running(Limiter::Slip, false);
    p.jam();
    p.run(2.0);
    let r = p.reading();
    let ((peak, off), (slipping, warm, holds, _)) = (r.shaft.unwrap(), r.slip.unwrap());
    println!(
        "jammed 2 s: shaft {peak:.0} N·m, plates {warm:.0} °C, holding {holds:.0} N·m, engine {:.0} rpm",
        r.engine_rpm
    );
    assert!(slipping && !off && peak < 1.12 * SETTING && warm < 250.0);
    p.run(13.0);
    let (_, hot, burnt, _) = p.reading().slip.unwrap();
    println!("15 s: plates {hot:.0} °C, holding {burnt:.0} N·m");
    assert!(hot > 250.0 && burnt < 0.9 * SETTING);
}

/// Rusted over a winter, the slip clutch holds past what the shaft can stand, and the jam twists the shaft off.
#[test]
fn a_slip_clutch_rusted_over_winter_twists_the_shaft_off() {
    let mut p = running(Limiter::Slip, true);
    assert!(p.reading().slip.unwrap().3, "still seized");
    p.jam();
    p.run(1.0);
    let (peak, off) = p.reading().shaft.unwrap();
    println!("rusted: the shaft carried {peak:.0} N·m of {:.0}", tube().breaks().value());
    assert!(off && (peak / tube().breaks().value() - 1.0).abs() < 0.01);
}

/// A jam throws the cam clutch out: the shaft turns on at next to no torque and the engine stays governed. Freed, it stays
/// out while the PTO turns; the PTO braked, it drops back in, and engaged again it drives.
#[test]
fn a_cam_clutch_cuts_out_and_comes_back_when_the_shaft_is_slowed() {
    let mut p = running(Limiter::Cam, false);
    p.jam();
    let least = least(&mut p, 2.0);
    let r = p.reading();
    println!("jammed: {r:?}");
    assert!(r.cut_out == Some(true) && r.stub_rpm > 540.0 && least > 0.95 * RATED && !r.shaft.unwrap().1);
    p.jam();
    p.run(2.0);
    assert_eq!(p.reading().cut_out, Some(true), "it stays out at speed");
    p.toggle();
    p.run(3.0);
    assert_eq!(p.reading().cut_out, Some(false), "slowed, it is back in");
    p.toggle();
    p.run(12.0);
    // With next to nothing to drive, the rotor's freewheel lets go and takes up again as the engine's governor hunts.
    let drives = (0..60).any(|_| {
        p.run(1.0 / 60.0);
        p.reading().driving
    });
    assert!(p.reading().rotor_rpm > 540.0 && drives, "{:?}", p.reading());
}

/// Bent 25° at the tractor, a plain joint turns the shaft 0.049 rad ahead of its stub and behind it twice a turn, and through the tube's 12.9 kN·m a radian its bolt feels hundreds of
/// newton metres more than the baler asks; on a wide-angle joint it feels no more than it does straight.
#[test]
fn a_shaft_bent_in_a_turn_hammers_its_bolt_unless_its_joint_is_wide_angled() {
    let run = |limiter: Limiter| {
        let mut p = PtoRig::with(limiter).unwrap();
        p.run(1.0);
        p.toggle();
        p.run(11.0);
        let started = p.reading();
        // Running, over a second.
        let (mut least, mut most) = (f64::MAX, 0.0_f64);
        for _ in 0..240 {
            p.step();
            let r = p.reading();
            (least, most) = (least.min(r.rotor_rpm), most.max(r.rotor_rpm));
        }
        println!(
            "{limiter:?}: {:.0} N·m at most, sheared {}, rotor {least:.1} to {most:.1} rpm",
            started.bolt_peak, started.sheared
        );
        started
    };
    let (straight, bent, wide) = (run(Limiter::Bolt), run(Limiter::Bent), run(Limiter::Wide));
    assert!(!straight.sheared && !wide.sheared && wide.bolt_peak < 1.1 * straight.bolt_peak);
    assert!(bent.sheared || bent.bolt_peak > straight.bolt_peak + 200.0);
}
