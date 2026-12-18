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
