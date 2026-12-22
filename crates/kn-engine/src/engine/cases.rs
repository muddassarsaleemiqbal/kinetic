//! ENG-02 (cold start) and ENG-05 (stall, hold and seizure) on the 4.5 L four.

use core::f64::consts::PI;

use super::rig::Shaft;
use super::tests::four_five;
use super::*;
use crate::governor::Governor;

const DT: f64 = 1.0 / 240.0;

/// A brake that opposes motion with `torque` (N·m) and never drives: a stiff ramp through rest, `(l₀, l₁)`.
fn brake(torque: f64, omega: f64) -> (f64, f64) {
    if omega.abs() < 0.5 { (0.0, -torque / 0.5) } else { (-torque * omega.signum(), 0.0) }
}

#[test]
fn eng_05_an_overload_stalls_with_a_rock_back_and_holds() {
    // ENG-05: governed at 1,400 rpm under 300 N·m, then a 900 N·m brake (above peak torque). The engine stalls to rest; after
    // its first stop it rocks back less than one compression interval (180° on a four) and stays stopped.
    let mut spec = four_five();
    spec.governor = Some(Governor::placed(1400.0 * PI / 30.0, 0.0, 2.0, 600.0, 6.0));
    let mut e = Engine::new(spec, 0.0, 101_325.0, 293.15, 363.15).unwrap();
    let mut shaft = Shaft { theta: 0.0, omega: 1400.0 * PI / 30.0, inertia: 2.0 };
    let (mut stopped, mut lo, mut hi, mut reverse) = (None, f64::MAX, f64::MIN, 0.0_f64);
    for k in 0..240 * 20 {
        let out = e.step(&Inputs::warm(shaft.theta, shaft.omega, DT, 1.0));
        let (l0, l1) = if k < 240 * 4 { (-300.0, 0.0) } else { brake(900.0, shaft.omega) };
        shaft.step(&out, l0, l1, DT);
        if stopped.is_none() && k > 240 * 4 && shaft.omega <= 0.0 {
            stopped = Some(k);
        }
        if let Some(at) = stopped {
            lo = lo.min(shaft.theta);
            hi = hi.max(shaft.theta);
            if k > at + 240 * 5 {
                reverse = reverse.max(-shaft.omega);
            }
        }
    }
    let at = stopped.expect("stalls");
    let rock = (hi - lo).to_degrees();
    println!(
        "stalled {:.2} s after the brake; rocked {rock:.1}°; final ω {}",
        f64::from(u32::try_from(at).unwrap() - 960) * DT,
        shaft.omega
    );
    assert!(rock < 180.0, "rock-back {rock}°");
    assert_eq!(shaft.omega, 0.0, "not held");
    assert!(reverse == 0.0, "turned backwards {reverse} rad/s after settling");
}

#[test]
fn eng_05_a_cut_oil_line_seizes_the_bearings_under_load() {
    // ENG-05: rated load at 2,200 rpm; the oil line cut at 2 s. The bearings seize within 15–45 s.
    let omega = 2200.0 * PI / 30.0;
    let mut e = Engine::new(four_five(), 0.0, 101_325.0, 293.15, 363.15).unwrap();
    let mut theta = 0.0;
    let mut seized = None;
    for k in 0..240 * 60 {
        let mut i = Inputs::warm(theta, omega, DT, 0.8);
        i.oil_supply = if k < 480 { 1.0 } else { 0.0 };
        let out = e.step(&i);
        theta += omega * DT;
        assert!(k < 480 || out.oil_pressure == 0.0);
        if seized.is_none() && e.bearings.seized() {
            seized = Some(f64::from(u32::try_from(k - 480).unwrap()) * DT);
        }
    }
    let t = seized.expect("seizes");
    println!("seized {t:.1} s after the cut; FMEP now {:.0} bar", e.bearings.seize_fmep() / 1e5);
    assert!((15.0..=45.0).contains(&t), "{t} s");
}

#[test]
fn a_placed_oil_circuits_pressure_is_what_the_bearings_run_on() {
    // Issue #151: an engine whose lubrication is a placed circuit runs on the gallery pressure it is given; given none
    // at rated load from 2 s on, as a cut line in that circuit leaves it, its bearings seize as ENG-05's do.
    let omega = 2200.0 * PI / 30.0;
    let mut e = Engine::new(four_five(), 0.0, 101_325.0, 293.15, 363.15).unwrap();
    let mut theta = 0.0;
    let mut seized = None;
    for k in 0..240 * 60 {
        let mut i = Inputs::warm(theta, omega, DT, 0.8);
        i.oil_pressure = Some(if k < 480 { 3.5e5 } else { 0.0 });
        let out = e.step(&i);
        theta += omega * DT;
        assert_eq!(out.oil_pressure, if k < 480 { 3.5e5 } else { 0.0 });
        if seized.is_none() && e.bearings.seized() {
            seized = Some(f64::from(u32::try_from(k - 480).unwrap()) * DT);
        }
    }
    let t = seized.expect("seizes");
    assert!((15.0..=45.0).contains(&t), "{t} s");
}

/// A cold start at `t` (K) with or without the glow plugs: a starter of 600 N·m at rest at 20 °C (its battery gives
/// 75 % of that at −20 °C) falling to none at 400 rpm,
/// cut out at 500 rpm; the governor at 800 rpm. Returns the speed after 15 s, rpm.
fn start(t: f64, glow: bool, stall: f64) -> f64 {
    let mut spec = four_five();
    spec.governor = Some(Governor::placed(800.0 * PI / 30.0, 0.0, 1.6, 600.0, 6.0));
    let mut e = Engine::new(spec, 0.3, 101_325.0, t, t).unwrap();
    let mut shaft = Shaft { theta: 0.3, omega: 0.0, inertia: 1.6 };
    let (mut top, mut engaged) = (0.0, true);
    for _ in 0..240 * 15 {
        let mut i = Inputs::warm(shaft.theta, shaft.omega, DT, 0.0);
        (i.t_ambient, i.t_coolant, i.t_oil, i.glow) = (t, t, t, glow);
        let out = e.step(&i);
        engaged &= shaft.omega < 500.0 * PI / 30.0;
        let starter = if engaged { stall * (1.0 - shaft.omega / (400.0 * PI / 30.0)).max(0.0) } else { 0.0 };
        shaft.step(&out, starter, 0.0, DT);
        top = shaft.omega * 30.0 / PI;
    }
    top
}

#[test]
fn eng_02_cold_it_starts_only_with_its_plugs_and_a_sound_battery() {
    // ENG-02's start: a sound starter (600 N·m warm; its battery gives 75 % at −20 °C) starts the four at −20 °C on its glow plugs
    // and not without; a weak one (300 N·m) cannot carry the cold oil past a compression, plugs or not. By itself it starts down
    // to freezing, where Laget, Pacaud and Perrin (2009, §7.1) found a direct-injection diesel to need its plugs.
    let warm = start(293.15, false, 600.0);
    let bare = [273.15, 263.15, 253.15].map(|t| start(t, false, 450.0));
    let glowing = start(253.15, true, 450.0);
    let weak = start(253.15, true, 300.0);
    println!(
        "20 °C {warm:.0} rpm; bare at 0, −10 and −20 °C {bare:.0?}; with plugs {glowing:.0}, a weak battery {weak:.0}"
    );
    assert!(warm > 700.0 && bare[0] > 700.0 && glowing > 700.0, "does not start");
    assert!(bare[1] < 400.0 && bare[2] < 400.0 && weak < 100.0, "starts without its plugs or its battery");
}
