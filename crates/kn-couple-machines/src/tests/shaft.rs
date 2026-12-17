//! DT-06 (`machines-drivetrain.md` §5.1, §6.2): a compliant shaft rings at `ω_n = √(K / J_eq)`, a lash takes up with
//! a clunk that keeps momentum, and a Hooke joint at 20° ripples its output between `cos β` and `1 / cos β`.

use core::f64::consts::{FRAC_PI_2, PI};

use kn_drivetrain::shaft::{CvJoint, HookeJoint, Torsion, TorsionSpec};
use kn_units::{NewtonMeterSecondsPerRadian, NewtonMetersPerRadian, Radians};

use super::rig::Rig;

/// A 1 and a 2 kg·m² shaft on a spring for `ω_n` = 2π · 5 Hz (`K = J_eq ω_n²` = 658 N·m/rad, `ω_n h` = 0.13), set
/// ringing by a relative speed and undamped, cross zero twist every half period: the period over 10 cycles is
/// `2π / ω_n` = 0.2 s within 0.5 % (Shigley ch. 3; the solver's spring, Newmark's `β = 1/2`, `γ = 1`, keeps the
/// frequency to `(ω h)² / 12`, 0.14 %). Momentum is kept to 1e-9.
#[test]
fn dt_06_a_compliant_shaft_rings_at_its_natural_frequency() {
    let mut rig = Rig::new();
    let (j1, j2) = (1.0, 2.0);
    let (a, b) = (rig.shaft(j1, 2.0), rig.shaft(j2, -1.0));
    let wn = 2.0 * PI * 5.0;
    let k = j1 * j2 / (j1 + j2) * wn * wn;
    let spec = TorsionSpec {
        stiffness: Some(NewtonMetersPerRadian::new(k)),
        damping: NewtonMeterSecondsPerRadian::new(0.0),
        lash: Radians::new(0.0),
    };
    let s = Torsion::new(&mut rig.line, (a, 1.0), (b, -1.0), spec);
    let s = rig.line.add(s);
    let h = rig.h();
    let mut crossings = Vec::new();
    let mut last = 0.0;
    for n in 1..=1200 {
        rig.step();
        let x = rig.line.get(s).unwrap().twist().value();
        if n > 1 && x * last < 0.0 {
            // Linear interpolation for the crossing's time.
            crossings.push(h * (f64::from(n - 1) + last / (last - x)));
        }
        last = x;
        assert!((j1 * rig.rate(a) + j2 * rig.rate(b)).abs() < 1e-9, "momentum");
    }
    let period = 2.0 * (crossings[20] - crossings[0]) / 20.0;
    let want = 2.0 * PI / wn;
    eprintln!("period {period} against {want}");
    assert!((period / want - 1.0).abs() < 5e-3, "period {period} against {want}");
}

/// A rigid lash of 0.02 rad: 0.1 kg·m² driven by 5 N·m from the middle of the play turns freely until it has taken up
/// half of it, at `t = √(δ J / τ)` = 0.02 s, then meets the 0.3 kg·m² shaft at rest and both go on together, momentum
/// kept, on the upper flank (side 1, the driver leading), the shaft holding back the driver by `τ J_b / (J_a + J_b)`.
#[test]
fn dt_06_a_lash_takes_up_with_a_clunk() {
    let mut rig = Rig::new();
    let (a, b) = (rig.shaft(0.1, 0.0), rig.shaft(0.3, 0.0));
    let spec =
        TorsionSpec { stiffness: None, damping: NewtonMeterSecondsPerRadian::new(0.0), lash: Radians::new(0.02) };
    let s = Torsion::new(&mut rig.line, (a, 1.0), (b, -1.0), spec);
    let s = rig.line.add(s);
    rig.line.apply(a, 5.0, 0.0);
    let h = rig.h();
    let t_meet = (0.02 * 0.1 / 5.0_f64).sqrt();
    let mut met = None;
    for n in 1..=48 {
        rig.step();
        let t = f64::from(n) * h;
        if met.is_none() && rig.rate(b) > 0.0 {
            met = Some(t);
        }
        if t < t_meet - h {
            assert_eq!(rig.rate(b), 0.0, "the driven shaft moved inside the play at {t}");
        }
    }
    let met = met.unwrap();
    assert!((met - t_meet).abs() <= h, "met at {met} s against {t_meet}");
    let t = 48.0 * h;
    // After the clunk both turn as one under the drive: momentum `τ t`, shared.
    let both = 5.0 * t / 0.4;
    assert!((rig.rate(a) - both).abs() < 1e-9 && (rig.rate(b) - both).abs() < 1e-9, "{} {}", rig.rate(a), rig.rate(b));
    let part = rig.line.get(s).unwrap();
    assert_eq!(part.side(), 1);
    assert!((part.torque().value() + 5.0 * 0.3 / 0.4).abs() < 1e-6, "{}", part.torque().value());
}

/// A compliant shaft from a geared shaft reads the hinges' twist: 10 N·m on a 0.03 kg·m² input geared 14.8:1 to a
/// 0.1 kg·m² axle, a half-shaft (10 kN·m/rad, 20 N·m·s/rad, with and without 0.01 rad of lash) to a 1 kg·m² wheel.
/// The twist the solver carries across steps is the axle's angle less the wheel's, to 1e-9 rad every step for 0.5 s
/// (without the fix for issue #114 it left them by 0.19 rad, `docs/decisions.md` §203, §242).
#[test]
fn a_geared_compliant_shaft_carries_the_hinges_twist() {
    for lash in [0.0, 0.01] {
        let mut rig = Rig::new();
        let (input, axle, wheel) = (rig.shaft(0.03, 0.0), rig.shaft(0.1, 0.0), rig.shaft(1.0, 0.0));
        rig.line.couple(&[(input, 1.0), (axle, -14.8)]);
        let spec = TorsionSpec {
            stiffness: Some(NewtonMetersPerRadian::new(10_000.0)),
            damping: NewtonMeterSecondsPerRadian::new(20.0),
            lash: Radians::new(lash),
        };
        let s = Torsion::new(&mut rig.line, (axle, 1.0), (wheel, -1.0), spec);
        let s = rig.line.add(s);
        rig.line.apply(input, 10.0, 0.0);
        let mut most: f64 = 0.0;
        for _ in 0..120 {
            rig.step();
            let twist = rig.line.get(s).unwrap().twist().value();
            let off = (twist - (rig.angle(axle) - rig.angle(wheel))).abs();
            most = most.max(off);
        }
        eprintln!(
            "lash {lash}: twist {} from the angles by at most {most:e}",
            rig.line.get(s).unwrap().twist().value()
        );
        assert!(most < 1e-9, "lash {lash}: the twist left the angles by {most}");
        assert!(rig.line.get(s).unwrap().twist().value() > lash / 2.0, "the shaft is loaded");
    }
}

/// A Hooke joint at `β` = 20°: a heavy input at 10 rad/s turns a light output whose speed ratio ripples between
/// `cos β` and `1 / cos β`, peak to peak `1 / cos β − cos β` = 0.12449 within 0.5 % (Wilson and Sadler ch. 9), twice a
/// turn. Two joints phased a quarter turn apart cancel: the output turns with the input to 1e-6.
#[test]
fn dt_06_a_hooke_joint_ripples_at_twice_shaft_speed_and_a_phased_pair_cancels() {
    let beta = 20f64.to_radians();
    let mut rig = Rig::new();
    let (input, middle, output) = (rig.shaft(1000.0, 10.0), rig.shaft(0.01, 10.0), rig.shaft(0.01, 10.0));
    let one = HookeJoint::new(&mut rig.line, input, middle, Radians::new(beta));
    let two = HookeJoint::new(&mut rig.line, middle, output, Radians::new(beta)).phased(Radians::new(FRAC_PI_2));
    rig.line.add(one);
    rig.line.add(two);
    let (mut lo, mut hi, mut worst) = (f64::MAX, f64::MIN, 0.0_f64);
    let mut peaks = 0;
    let mut rising = false;
    let mut last = 1.0;
    for n in 1..=480 {
        rig.step();
        let r = rig.rate(middle) / rig.rate(input);
        if n > 24 {
            lo = lo.min(r);
            hi = hi.max(r);
            worst = worst.max((rig.rate(output) / rig.rate(input) - 1.0).abs());
            if rising && r < last {
                peaks += 1;
            }
        }
        rising = r > last;
        last = r;
    }
    let want = 1.0 / beta.cos() - beta.cos();
    eprintln!("ripple {} against {want}, pair {worst:e}, {peaks} peaks", hi - lo);
    assert!(((hi - lo) / want - 1.0).abs() < 5e-3, "ripple {} against {want}", hi - lo);
    // 10 rad/s for 1.9 s is 3.0 turns: twice a turn, about 6 peaks.
    assert!((5..=7).contains(&peaks), "{peaks} peaks");
    assert!(worst < 1e-6, "the phased pair left {worst}");
}

/// A CV joint holds unit ratio exactly.
#[test]
fn a_cv_joint_turns_its_output_with_its_input() {
    let mut rig = Rig::new();
    let (a, b) = (rig.shaft(0.2, 3.0), rig.shaft(0.1, 0.0));
    CvJoint::new(&mut rig.line, a, b);
    rig.step();
    assert!((rig.rate(a) - 2.0).abs() < 1e-9 && (rig.rate(b) - 2.0).abs() < 1e-9);
}
