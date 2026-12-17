#![expect(clippy::as_conversions, reason = "test arithmetic on step counts and times")]

use kn_units::{Meters, MetersPerSecond, Newtons, RadiansPerSecond, Seconds, SquareMeters};

use super::rig::{G, H, Rig};
use super::{Carcass, CarcassStiffness, SeriesRows, TurnRow, bore_torque, transport, zero_order_hold};
use crate::brush::{Brush, Savkoor};

fn car_brush() -> Brush {
    Brush {
        slip_stiffness: Newtons::new(80e3),
        cornering_stiffness: Newtons::new(60e3),
        friction: [1.0, 0.95],
        half_length: Meters::new(0.07),
    }
}

/// The lateral force of a tyre rolling at `speed`, its hub moved sideways by `lateral` (velocity at each step), from
/// the row alone: TY-R1's kinematic rig.
fn lateral_response(speed: f64, steps: usize, lateral: impl Fn(usize) -> f64) -> Vec<f64> {
    let brush = car_brush();
    let k = 60e3 / 0.4;
    let stiffness = CarcassStiffness { spring: [80e3 / 0.15, k], damper: [0.0; 2], torsion: 0.0, torsion_damper: 0.0 };
    let load = Newtons::new(4000.0);
    let mut c = Carcass::on(MetersPerSecond::new(speed), brush.half_length);
    let mut out = Vec::with_capacity(steps);
    for n in 1..=steps {
        let rolling = MetersPerSecond::new(speed);
        let (v, s) = transport(c.transport, rolling, brush.half_length, Seconds::new(H));
        let rows = SeriesRows::build(&c, &stiffness, (&brush, load), &Savkoor::NONE, v, Seconds::new(H));
        let slip = [MetersPerSecond::new(0.0), MetersPerSecond::new(lateral(n))];
        let f = rows.force_at(slip);
        rows.finish(&mut c, &stiffness, f, slip[1].abs());
        c.transport = s;
        out.push(f[1].value());
    }
    out
}

#[test]
fn ty_r1_a_step_steer_relaxes_as_e_to_the_minus_s_over_sigma() {
    // A 1e-4 rad step at 2–40 m/s: F_y = C_α tan α (1 − e^{−V t / σ}), σ = C_α / k = 0.4 m, at every step within 1 %
    // of the final force (the zero-order hold makes it exact for a constant input, up to the brush's curvature).
    for &v in &[2.0, 10.0, 20.0, 40.0] {
        let ta = 1e-4;
        let f = lateral_response(v, 480, |_| -v * ta);
        let fin = 60e3 * ta;
        let worst = f
            .iter()
            .enumerate()
            .map(|(n, f)| {
                let t = H * (n as f64 + 1.0);
                (f - fin * (1.0 - libm::exp(-v * t / 0.4))).abs() / fin
            })
            .fold(0.0, f64::max);
        println!("TY-R1 step at {v} m/s: worst {:.2e} of the final force", worst);
        assert!(worst < 0.01);
    }
}

#[test]
fn ty_r1_a_sine_steer_follows_the_first_order_lag() {
    // Hub moved y = Y sin ωt (its positions exact at each step); the response against C (−jωY/V) / (1 + jωσ/V).
    let y0 = 1e-4;
    for &v in &[2.0, 10.0, 20.0, 40.0] {
        for &hz in &[0.5, 1.0, 2.0, 5.0] {
            let w = 2.0 * core::f64::consts::PI * hz;
            let pos = |n: usize| y0 * libm::sin(w * H * n as f64);
            let steps = (8.0 / hz / H) as usize + 2400;
            let f = lateral_response(v, steps, |n| (pos(n) - pos(n - 1)) / H);
            // Least squares on the last 4 periods: F ≈ p sin ωt + q cos ωt.
            let start = steps - (4.0 / hz / H) as usize;
            let (mut ss, mut cc, mut sc, mut fs, mut fc) = (0.0, 0.0, 0.0, 0.0, 0.0);
            for (n, fv) in f.iter().enumerate().skip(start) {
                let t = H * (n as f64 + 1.0);
                let (s, c) = (libm::sin(w * t), libm::cos(w * t));
                (ss, cc, sc, fs, fc) = (ss + s * s, cc + c * c, sc + s * c, fs + fv * s, fc + fv * c);
            }
            let det = ss * cc - sc * sc;
            let (p, q) = ((fs * cc - fc * sc) / det, (fc * ss - fs * sc) / det);
            // Continuous: −jωY C / V / (1 + jωσ/V) = A e^{jφ}; F = A sin(ωt + φ) with the input's sin as reference.
            let (re, im) = (1.0, w * 0.4 / v);
            let mag = w * y0 * 60e3 / v / libm::hypot(re, im);
            let phase = -core::f64::consts::FRAC_PI_2 - libm::atan2(im, re);
            let (gain, ph) = (libm::hypot(p, q) / mag, libm::atan2(q, p) - phase);
            let ph = libm::remainder(ph, 2.0 * core::f64::consts::PI);
            println!("TY-R1 sine {v} m/s {hz} Hz: gain {gain:.4}, phase {:+.3}°", ph.to_degrees());
            assert!((gain - 1.0).abs() < 0.02 && ph.to_degrees().abs() < 2.0);
        }
    }
}

#[test]
fn the_zero_order_hold_is_exact_and_tends_to_the_step() {
    let h = Seconds::new(0.01);
    assert_eq!(zero_order_hold(h, Seconds::new(f64::INFINITY)), h);
    let he = zero_order_hold(h, Seconds::new(0.02)).value();
    // 1 / (1 + h_e / τ) = e^{−h/τ}.
    assert!((1.0 / (1.0 + he / 0.02) - libm::exp(-0.5)).abs() < 1e-15);
    assert!((zero_order_hold(h, Seconds::new(1e9)).value() / 0.01 - 1.0).abs() < 1e-10);
}

/// The step where a stop first comes, its distance, and the steps after it.
fn brake_to_rest(v0: f64, torque: f64) -> (Rig, f64, Vec<f64>) {
    let mut rig = Rig::car(0.0, v0);
    let mut stop = None;
    let mut after = Vec::new();
    for _ in 0..(20.0 / H) as usize {
        rig.step(torque, 0.0, 0.0, 0.0);
        if stop.is_none() && rig.v <= 0.0 {
            stop = Some(rig.x);
        }
        if stop.is_some() {
            after.push(rig.v);
        }
    }
    (rig, stop.unwrap(), after)
}

#[test]
fn l1_a_braked_wheel_stops_at_the_rigid_hand_value_at_the_step() {
    // Brake torque 0.6 μ N r (no lock): rigid deceleration T / (r (m + I / r²)); the stop at the step is
    // v₀² / 2a − v₀ h / 2 (`tyre-RESULTS.md`: the corrected L1).
    for &v0 in &[10.0, 1.0] {
        let rig = Rig::car(0.0, v0);
        let t = 0.6 * rig.load() * rig.radius;
        let a = t / (rig.radius * (rig.mass + rig.inertia / (rig.radius * rig.radius)));
        let hand = v0 * v0 / (2.0 * a) - v0 * H / 2.0;
        let (_, d, _) = brake_to_rest(v0, t);
        println!("L1 from {v0} m/s: {d:.5} m against {hand:.5} m ({:+.3} %)", 100.0 * (d / hand - 1.0));
        assert!((d / hand - 1.0).abs() < 0.01);
    }
}

#[test]
fn l1_after_the_stop_the_hub_rings_down_in_the_carcass_mode() {
    // The wheel locked by its brake, the hub on the carcass: the discrete map's own eigenvalue gives the decay per
    // step and the frequency (`tyre-RESULTS.md`: replaces "no sign flip after the stop").
    let rig = Rig::car(0.0, 10.0);
    let t = 0.6 * rig.load() * rig.radius;
    let (end, _, after) = brake_to_rest(10.0, t);
    assert!(end.v.abs() < 1e-6 && end.omega.abs() < 1e-9);
    // Map (u, v) → (u₁, v₁) at V = 0: F = k u₀ − v₁ / D, v₁ = v₀ + h F / m, u₁ = D (c u₀ + h F).
    let (k, c, m) = (rig.stiffness.spring[0], rig.stiffness.damper[0], rig.mass);
    let d = 1.0 / (H * k + c);
    let map = |u: f64, v: f64| {
        let v1 = (v + H * k * u / m) / (1.0 + H / (m * d));
        let f = k * u - v1 / d;
        (d * (c * u + H * f), v1)
    };
    // The map is linear: its matrix's eigenvalues from two unit columns.
    let (a11, a21) = map(1.0, 0.0);
    let (a12, a22) = map(0.0, 1.0);
    let (tr, det) = (a11 + a22, a11 * a22 - a12 * a21);
    let modulus = libm::sqrt(det);
    let angle = libm::acos(0.5 * tr / modulus);
    // Successive positive peaks of the hub's speed after the stop.
    let peaks: Vec<(usize, f64)> = (1..after.len() - 1)
        .filter(|&n| after[n] > after[n - 1] && after[n] >= after[n + 1] && after[n] > 1e-7)
        .map(|n| (n, after[n]))
        .collect();
    let ((n0, p0), (n1, p1)) = (peaks[0], peaks[1]);
    let measured = p1 / p0;
    let predicted = libm::pow(modulus, (n1 - n0) as f64);
    let period = 2.0 * core::f64::consts::PI / angle;
    println!(
        "L1 carcass mode: ratio {measured:.4} against {predicted:.4}; period {} steps against {period:.2}",
        n1 - n0
    );
    assert!((measured / predicted - 1.0).abs() < 0.05);
    assert!(((n1 - n0) as f64 - period).abs() <= 1.0);
}

/// A rig on 20° held by its brake for `seconds`, returning its positions each step.
fn hold(rig: &mut Rig, seconds: f64, push: impl Fn(f64) -> f64, pitch: impl Fn(f64) -> f64) -> Vec<f64> {
    let n = (seconds / H) as usize;
    (0..n)
        .map(|i| {
            let t = H * i as f64;
            rig.step(5000.0, 0.0, push(t), pitch(t));
            rig.x
        })
        .collect()
}

#[test]
fn l2_a_braked_wheel_holds_on_20_degrees_at_its_static_deflection() {
    let mut rig = Rig::car(20.0, 0.0);
    let xs = hold(&mut rig, 60.0, |_| 0.0, |_| 0.0);
    let hand = rig.mass * G * libm::sin(rig.slope) / rig.stiffness.spring[0];
    let x = *xs.last().unwrap();
    let rate = (x - xs[xs.len() - 2401]).abs() / 10.0;
    println!("L2: {:.4} mm against F/k {:.4} mm; rate {rate:.2e} m/s over the last 10 s", -1e3 * x, 1e3 * hand);
    assert!((-x - hand).abs() < 0.5e-3);
    assert!(rate < 1e-9);
}

#[test]
fn l3_a_rocked_braked_wheel_on_20_degrees_does_not_creep() {
    // Reduced to one tyre: the occupants' 800 N at 2.1 Hz along the slope and the body's pitch of 8 mrad at 1.3 Hz
    // (1.5 kN·m on a car's pitch stiffness of about 0.18 MN·m/rad) turning the locked wheel with it. The planar car of
    // `tyres.md` §7 waits for the vehicle (plan 1.14).
    let w1 = 2.0 * core::f64::consts::PI * 2.1;
    let w2 = 2.0 * core::f64::consts::PI * 1.3;
    let run = |gate: bool| {
        let mut rig = Rig::car(20.0, 0.0);
        rig.gate = gate;
        let xs = hold(&mut rig, 60.0, |t| 800.0 * libm::sin(w1 * t), |t| 8e-3 * w2 * libm::cos(w2 * t));
        // Means over whole seconds (whole cycles of both at 10 s).
        let mean = |from: f64| xs[(from / H) as usize..((from + 10.0) / H) as usize].iter().sum::<f64>() / (10.0 / H);
        let creep = (mean(50.0) - mean(10.0)) / 40.0 * 60.0;
        let settle = mean(10.0);
        (creep, settle)
    };
    let (creep, settle) = run(true);
    let (open, _) = run(false);
    println!("L3: creep {:.4} mm/min (ungated {:.3}), settled {:.3} mm", 1e3 * creep, 1e3 * open, 1e3 * settle);
    assert!(creep.abs() * 1e3 <= 0.05);
    assert!(creep.abs() * 50.0 / 60.0 <= 1e-3);
}

#[test]
fn l4_stopping_on_the_slope_steps_the_tread_no_more_than_the_brake_locking() {
    // Rolling down 20° at 2 m/s, the brake ramped to 1.5× the hold over 0.2 s. A step in the tread's force is a jump
    // in its second difference (the carcass's swing after the stop keeps that near ω² h² of its amplitude, ~13 N);
    // the largest after the ramp, and the tread's own step where the brake locks, against the brake's step there,
    // at the tread (`/ r`).
    let mut rig = Rig::car(20.0, -2.0);
    let hold = rig.mass * G * libm::sin(rig.slope) * rig.radius;
    let (mut prev, mut before) = (super::rig::Solved::default(), 0.0);
    let (mut jump, mut lock, mut at_lock) = (0.0f64, 0.0f64, 0.0f64);
    for n in 0..(6.0 / H) as usize {
        let t = H * n as f64;
        let s = rig.step(1.5 * hold * (t / 0.2).min(1.0), 0.0, 0.0, 0.0);
        if t > 0.2 + 2.0 * H {
            jump = jump.max((s.tread - 2.0 * prev.tread + before).abs());
        }
        if prev.brake.abs() >= prev.brake_max * (1.0 - 1e-9) && s.brake.abs() < s.brake_max * (1.0 - 1e-9) {
            lock = lock.max((s.brake - prev.brake).abs() / rig.radius);
            at_lock = at_lock.max((s.tread - prev.tread).abs());
        }
        before = prev.tread;
        prev = s;
    }
    println!("L4: brake locking step {lock:.1} N; tread step there {at_lock:.1} N, largest tread jump {jump:.1} N");
    assert!(lock > 0.0 && at_lock <= 1.05 * lock && jump <= 1.05 * lock);
}

#[test]
fn l5_a_hill_start_rolls_back_less_than_5_mm_without_chatter() {
    let mut rig = Rig::car(20.0, 0.0);
    let hold_torque = rig.mass * G * libm::sin(rig.slope) * rig.radius;
    hold(&mut rig, 2.0, |_| 0.0, |_| 0.0);
    let x0 = rig.x;
    let (mut lowest, mut flips, mut last) = (x0, 0, 0.0f64);
    for n in 0..(3.0 / H) as usize {
        let ramp = (H * n as f64).min(1.0);
        rig.step(5000.0 * (1.0 - ramp), 1.2 * hold_torque * ramp, 0.0, 0.0);
        lowest = lowest.min(rig.x);
        if rig.v.abs() > 1e-4 {
            if last != 0.0 && rig.v.signum() != last {
                flips += 1;
            }
            last = rig.v.signum();
        }
    }
    println!("L5: rollback {:.3} mm, {flips} direction changes, climbed {:.2} m", 1e3 * (x0 - lowest), rig.x - x0);
    assert!(x0 - lowest <= 5e-3 && flips <= 1 && rig.x > x0);
}

#[test]
fn l6_parking_steer_meets_the_twist_then_the_bore_torque_and_the_patch_stays() {
    let brush = car_brush();
    let (mu, fz) = (1.0, Newtons::new(4000.0));
    let area = SquareMeters::new(2.0 * 0.07 * 0.17);
    let bound = bore_torque(mu, fz, area);
    let hand = 3.0 * core::f64::consts::PI / 16.0 * 4000.0 * libm::sqrt(0.0238 / core::f64::consts::PI);
    assert!((bound.value() - hand).abs() < 1e-9 * hand);
    let stiffness = CarcassStiffness { spring: [0.0; 2], damper: [0.0; 2], torsion: 1500.0, torsion_damper: 0.0 };
    let spin = super::spin_stiffness(brush.slip_stiffness, Meters::new(0.17));
    let mut c = Carcass::default();
    let mut torques = Vec::new();
    // Steered at 0.5 rad/s for 1 s at a standstill, then held 10 s, then rolled 2 m at 1 m/s.
    for n in 0..(13.0 / H) as usize {
        let t = H * n as f64;
        let rate = if t < 1.0 { 0.5 } else { 0.0 };
        let rolling = if t >= 11.0 { 1.0 } else { 0.0 };
        let (v, s) = transport(c.transport, MetersPerSecond::new(rolling), brush.half_length, Seconds::new(H));
        let row = TurnRow::build(&c, &stiffness, spin, v, bound, Seconds::new(H));
        let tq = row.torque_at(RadiansPerSecond::new(rate));
        row.finish(&mut c, &stiffness, tq);
        c.transport = s;
        torques.push(tq.value());
    }
    let at = |t: f64| torques[(t / H) as usize];
    println!(
        "L6: torque {:.1} N·m at 1 s (bore {:.1}), {:.1} at 11 s, {:.2} at 13 s",
        at(0.99),
        hand,
        at(10.99),
        at(12.99)
    );
    // The twist first: 1500 N·m/rad × 0.5 rad/s × the time.
    let twist = 1500.0 * 0.5 * H * (torques.len().min((0.1 / H) as usize + 1)) as f64;
    assert!((at(0.1) + twist).abs() < 1e-9 * twist);
    // Then the bore torque, held exactly while the wheel stands, then relaxed by rolling.
    assert!((at(0.99) + hand).abs() < 1e-9 * hand);
    assert!((at(10.99) - at(1.01)).abs() < 1e-9 * hand);
    assert!(at(12.99).abs() < 0.05 * hand);
}

#[test]
fn a_cambered_tyre_rolling_straight_settles_at_its_camber_thrust() {
    // Camber 3° on a radial (k_γ 0.11) at 20 m/s: F_y → the brush's force at σ_y = k_γ sin γ.
    let brush = car_brush();
    let stiffness =
        CarcassStiffness { spring: [80e3 / 0.15, 60e3 / 0.4], damper: [0.0; 2], torsion: 0.0, torsion_damper: 0.0 };
    let load = Newtons::new(4000.0);
    let offset = crate::load::Camber::RADIAL.slip(kn_units::Radians::new(3f64.to_radians()));
    let mut c = Carcass::on(MetersPerSecond::new(20.0), brush.half_length);
    let mut f = [Newtons::new(0.0); 2];
    for _ in 0..480 {
        let (v, s) = transport(c.transport, MetersPerSecond::new(20.0), brush.half_length, Seconds::new(H));
        let mut rows = SeriesRows::build(&c, &stiffness, (&brush, load), &Savkoor::NONE, v, Seconds::new(H));
        rows.offset(crate::brush::Slip { x: 0.0, y: offset });
        f = rows.force_at([MetersPerSecond::new(0.0); 2]);
        rows.finish(&mut c, &stiffness, f, MetersPerSecond::new(0.0));
        c.transport = s;
    }
    let hand = brush.force(crate::brush::Slip { x: 0.0, y: offset }, load, 1.0).force[1].value();
    assert!((f[1].value() / hand - 1.0).abs() < 1e-6, "{} against {hand}", f[1]);
}
