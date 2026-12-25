//! The rotor stepped in time against hand calculations: uniform inflow in hover, a free disc that stays put in space
//! while its hub pitches, and AERO-06's inflow lag and flapping phase.

use core::f64::consts::{PI, TAU};

use kn_aero_surface::Section;
use kn_math::{DVec3, det};
use kn_units::{KilogramMetersSquared, KilogramsPerCubicMeter, Meters, MetersPerSecond, NewtonMetersPerRadian};
use kn_units::{Radians, RadiansPerSecond, Seconds};

use super::{Controls, Hub, Motion, Rotor, State};
use crate::{Blade, MASS_MEAN, MEASURED_INDUCED, Twist, measured_slope};

const RATE: f64 = 1.0 / 240.0;

/// NACA 0012 as AERO-04 flies it (see the hover checks).
fn naca_0012() -> Section {
    Section {
        lift_slope: 5.73,
        zero_lift: Radians::new(0.0),
        lift_max: 1.4,
        lift_min: -1.4,
        drag_min: 0.01,
        drag_lift: 0.0,
        moment: 0.0,
        thickness: 0.12,
        aspect: 1.0e3,
        reynolds: 0.0,
    }
}

/// AERO-04's rotor: two blades of R 3.85 m and c 0.18 m, −8° twist, with a Lock number of 8.
pub(super) fn light(hub: Hub) -> Rotor {
    let blade = Blade {
        radius: Meters::new(3.85),
        chord: Meters::new(0.18),
        count: 2,
        root: 0.1,
        twist: Twist::Linear(Radians::new(-8.0_f64.to_radians())),
        section: naca_0012(),
        slope: measured_slope(Meters::new(3.85), Meters::new(0.18)),
        induced: MEASURED_INDUCED,
    };
    let mut rotor = Rotor {
        blade,
        hub,
        inertia: KilogramMetersSquared::new(1.0),
        hinge: Meters::ZERO,
        spring: NewtonMetersPerRadian::new(0.0),
        precone: Radians::new(0.0),
        pitch_flap: 0.0,
        stop: Radians::new(0.3),
        tip: super::tip_factor(2, 0.0035),
    };
    rotor.inertia = KilogramMetersSquared::new(rotor.lock(KilogramsPerCubicMeter::new(1.225)) / 8.0);
    rotor
}

pub(super) fn hover(spin: f64) -> Motion {
    Motion {
        air: DVec3::ZERO,
        rate: DVec3::ZERO,
        acceleration: DVec3::ZERO,
        spin: RadiansPerSecond::new(spin),
        density: KilogramsPerCubicMeter::new(1.225),
        sound: MetersPerSecond::new(340.3),
        height: None,
    }
}

fn collective(theta: f64) -> Controls {
    Controls { collective: Radians::new(theta), ..Controls::default() }
}

/// Steps for `time` seconds at 240 Hz, handing each step's wrench and state to `each`.
fn run(
    state: &mut State,
    rotor: &Rotor,
    motion: &Motion,
    controls: &Controls,
    time: f64,
    mut each: impl FnMut(f64, &State, DVec3),
) {
    let mut t = 0.0;
    while t < time - 0.5 * RATE {
        let wrench = state.step(rotor, motion, controls, Seconds::new(RATE));
        t += RATE;
        each(t, state, wrench.force);
    }
}

/// The thrust coefficient with the inflow frozen at its present value (a step too short to move it).
fn frozen(state: &State, rotor: &Rotor, motion: &Motion, controls: &Controls, lambda: f64) -> f64 {
    let mut probe = state.clone();
    probe.inflow.states[0] = lambda;
    let force = probe.step(rotor, motion, controls, Seconds::new(1.0e-9)).force;
    let scale = probe.scale();
    force.z / (motion.density.value() * rotor.blade.disc() * scale * scale)
}

/// The inflow's time constant after a collective step from `from` to `to`, measured from the slope of `ln |λ₀ − λ_end|`
/// while the gap closes from 30 % to 3 %, and the linear formula's at the end state, both in seconds.
fn lag(from: f64, to: f64) -> (f64, f64) {
    let rotor = light(Hub::Rigid);
    let motion = hover(55.5);
    let mut state = State::new(&rotor);
    run(&mut state, &rotor, &motion, &collective(from), 4.0, |_, _, _| {});
    let start = state.inflow.states[0];
    let mut settled = state.clone();
    run(&mut settled, &rotor, &motion, &collective(to), 6.0, |_, _, _| {});
    let end = settled.inflow.states[0];
    let epsilon = 1.0e-5;
    let thrust = |lambda| frozen(&settled, &rotor, &motion, &collective(to), lambda);
    let slope = (thrust(end + epsilon) - thrust(end - epsilon)) / (2.0 * epsilon);
    let expected = MASS_MEAN / ((4.0 * end - slope) * 55.5);
    let (mut n, mut st, mut sl, mut stt, mut stl) = (0.0, 0.0, 0.0, 0.0, 0.0);
    run(&mut state, &rotor, &motion, &collective(to), 1.0, |t, s, _| {
        let gap = (end - s.inflow.states[0]) / (end - start);
        if (0.03..=0.3).contains(&gap) {
            let l = gap.ln();
            (n, st, sl, stt, stl) = (n + 1.0, st + t, sl + l, stt + t * t, stl + t * l);
        }
    });
    let fitted = (n * stl - st * sl) / (n * stt - st * st);
    (-1.0 / fitted, expected)
}

/// Four rigid blades of ideal twist with no tip loss in hover: uniform inflow, so by hand (small angles)
/// `C_T = (σ a / 4)(θ_t − λ)(1 − r₀²)` and Pitt and Peters's steady `C_T = 2 λ²`; with `σ` = 0.05, `a = 2π`, `θ_t` =
/// 0.05 and `r₀` = 0.15, `λ` = 0.028 543 and `C_T` = 0.001 629 4. Within 0.5 %, as the hover checks' small angles.
#[test]
fn hover_by_hand() {
    let count = 4;
    let blade = Blade {
        radius: Meters::new(1.0),
        chord: Meters::new(0.05 * PI / f64::from(count)),
        count,
        root: 0.15,
        twist: Twist::Ideal,
        section: Section { lift_max: 9.0, lift_min: -9.0, ..Section::thin(0.01) },
        slope: 1.0,
        induced: 1.0,
    };
    let rotor = Rotor { blade, tip: 1.0, ..light(Hub::Rigid) };
    let motion = Motion { sound: MetersPerSecond::new(1.0e9), ..hover(10.0) };
    let mut state = State::new(&rotor);
    let mut thrust = 0.0;
    run(&mut state, &rotor, &motion, &collective(0.05 / 0.75), 5.0, |_, _, f| thrust = f.z);
    let k = 0.05 * 2.0 * PI * (1.0 - 0.15 * 0.15) / 4.0;
    let lambda = (-k + (k * k + 8.0 * k * 0.05).sqrt()) / 4.0;
    let expected = 2.0 * lambda * lambda;
    let measured = thrust / (1.225 * PI * 100.0);
    assert!((measured / expected - 1.0).abs() < 5.0e-3, "C_T {measured}, by hand {expected}");
    assert!((state.inflow.states[0] / lambda - 1.0).abs() < 5.0e-3, "{:?}, λ {lambda}", state.inflow);
}

/// In a vacuum a disc hinged at its centre is a free gyroscope: while its hub pitches nose-up at `q` it stays put in
/// space, so relative to the hub it tilts the other way. To first order the flap equation is then
/// `β̈ + Ω² β = −2 q Ω sin ψ`, forced at resonance, and from rest `β = q t cos ψ − (q / Ω) cos ψ₀ sin Ω t` (rotating
/// the disc by `−q t` about `y` lifts the blade at `ψ = 0`). At `q` = 0.01 rad/s, Ω = 30 rad/s and `t` = 2 s the tilt
/// is 0.02 rad; the terms left out are of its cube, so within 1e-4. (At five times the tilt the gap grows 125 times.)
#[test]
fn a_free_disc_holds_its_plane() {
    let (q, spin, time) = (0.01, 30.0, 2.0);
    let rotor = Rotor { blade: Blade { count: 3, ..light(Hub::Articulated).blade }, ..light(Hub::Articulated) };
    let motion = Motion { rate: DVec3::new(0.0, q, 0.0), density: KilogramsPerCubicMeter::new(0.0), ..hover(spin) };
    let mut state = State::new(&rotor);
    run(&mut state, &rotor, &motion, &Controls::default(), time, |_, _, _| {});
    for b in 0..3 {
        let start = TAU * f64::from(b) / 3.0;
        let psi = state.azimuth.value() + start;
        let expected = q * time * psi.cos() - q / spin * start.cos() * (spin * time).sin();
        let flap = state.flap(&rotor, b);
        assert!((flap - expected).abs() < 1.0e-4, "blade {b}: {flap} against {expected}");
    }
}

/// AERO-06, collective: after a 2° step from 9°, λ₀ closes on its new value at Pitt and Peters's time constant with
/// the blades' own feedback, `τ = M₁₁ / ((4 λ₀ − ∂C_T/∂λ₀) Ω)` (Peters and HaQuang 1988; Leishman 2006 §10.4), with
/// `∂C_T/∂λ₀` the model's own at the new state (about `−σ a / 4`). Measured from the tail's exponential, within 3 %.
#[test]
fn aero_06_inflow_time_constant() {
    for step in [0.1_f64, 2.0] {
        let (measured, expected) = lag(0.157, 0.157 + step.to_radians());
        assert!((measured / expected - 1.0).abs() < 0.03, "{step}°: τ {measured} s against {expected} s");
    }
}

/// AERO-06, cyclic: with a free hinge at the shaft the flap answers 1/rev pitch at resonance, so the tip path plane
/// lags the pitch by 90°: `θ_1s` = 2° (pitch highest at ψ = 90°) puts the highest flap at ψ = 180°. Fitted over 20
/// revolutions at 240 Hz, within ±3°.
#[test]
fn aero_06_flap_lags_pitch_by_a_quarter_turn() {
    let rotor = light(Hub::Articulated);
    let motion = hover(55.5);
    let controls = Controls { sine: Radians::new(2.0_f64.to_radians()), ..collective(0.157) };
    let mut state = State::new(&rotor);
    run(&mut state, &rotor, &motion, &controls, 3.0, |_, _, _| {});
    // Least squares of β = b₀ + b_c cos ψ + b_s sin ψ over (ψ, β) samples of the first blade.
    let mut normal = [[0.0; 3]; 3];
    let mut right = [0.0; 3];
    run(&mut state, &rotor, &motion, &controls, 20.0 * TAU / 55.5, |_, s, _| {
        let psi = s.azimuth.value();
        let basis = [1.0, psi.cos(), psi.sin()];
        let beta = s.flap(&rotor, 0);
        for (row, &bi) in normal.iter_mut().zip(&basis) {
            for (cell, &bj) in row.iter_mut().zip(&basis) {
                *cell += bi * bj;
            }
        }
        for (cell, &bi) in right.iter_mut().zip(&basis) {
            *cell += bi * beta;
        }
    });
    let [b0, bc, bs] = solve(normal, right);
    let highest = bs.atan2(bc).to_degrees().rem_euclid(360.0);
    assert!((highest - 180.0).abs() < 3.0, "highest flap at {highest}° (coning {b0}, b_c {bc}, b_s {bs})");
    // About 2° of tilt for 2° of cyclic: the free hinge gives equal and opposite tilt, `b_c = −θ_1s`.
    assert!((bc.hypot(bs).to_degrees() - 2.0).abs() < 0.2, "tilt {}°", bc.hypot(bs).to_degrees());
}

/// A 3×3 linear solve by Cramer's rule.
fn solve(m: [[f64; 3]; 3], r: [f64; 3]) -> [f64; 3] {
    let det = |a: [[f64; 3]; 3]| {
        let [[a, b, c], [d, e, f], [g, h, i]] = a;
        a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    };
    let whole = det(m);
    let column = |k: usize| {
        let mut a = m;
        for (row, &value) in a.iter_mut().zip(&r) {
            if let Some(cell) = row.get_mut(k) {
                *cell = value;
            }
        }
        det(a) / whole
    };
    [column(0), column(1), column(2)]
}

/// A propeller in axial flight: four rigid blades of ideal twist with no tip loss, climbing at `λ_c` = 0.02. By hand
/// (uniform inflow, small angles), `C_T = (σ a / 4)(θ_t − λ_c − λ_i)(1 − r₀²) = 2 λ_i (λ_c + λ_i)`; with `σ` = 0.05,
/// `a = 2π`, `θ_t` = 0.08 and `r₀` = 0.15, `λ_i` = 0.030 98 and `C_T` = 0.003 158. Within 0.5 %.
#[test]
fn a_propeller_climbing_by_hand() {
    let count = 4;
    let blade = Blade {
        radius: Meters::new(1.0),
        chord: Meters::new(0.05 * PI / f64::from(count)),
        count,
        root: 0.15,
        twist: Twist::Ideal,
        section: Section { lift_max: 9.0, lift_min: -9.0, ..Section::thin(0.01) },
        slope: 1.0,
        induced: 1.0,
    };
    let rotor = Rotor { blade, tip: 1.0, ..light(Hub::Rigid) };
    let climb = 0.02;
    let motion = Motion { air: DVec3::new(0.0, 0.0, -climb * 10.0), sound: MetersPerSecond::new(1.0e9), ..hover(10.0) };
    let mut state = State::new(&rotor);
    let mut thrust = 0.0;
    run(&mut state, &rotor, &motion, &collective(0.08 / 0.75), 5.0, |_, _, f| thrust = f.z);
    let k = 0.05 * 2.0 * PI * (1.0 - 0.15 * 0.15) / 4.0;
    // 2λ² + (2λ_c + k) λ − k (θ_t − λ_c) = 0.
    let b = 2.0 * climb + k;
    let lambda = (-b + (b * b + 8.0 * k * (0.08 - climb)).sqrt()) / 4.0;
    let expected = 2.0 * lambda * (climb + lambda);
    let measured = thrust / (1.225 * PI * 100.0);
    assert!((measured / expected - 1.0).abs() < 5.0e-3, "C_T {measured}, by hand {expected}");
}

/// AERO-11: a two-bladed teetering tail rotor (R 0.535 m, c 0.101 m, `δ₃` = 45°, Lock number 4) at 267 rad/s in
/// edgewise flow at `μ` = 0.25, 8° collective. At 240 Hz its step sweeps 64° of azimuth; cut into sub-intervals it
/// gives a mean thrust within 2 % of the same model at 48 kHz, averaged over 40 revolutions after 0.5 s.
#[test]
fn aero_11_tail_rotor_in_edgewise_flow() {
    let blade = Blade {
        radius: Meters::new(0.535),
        chord: Meters::new(0.101),
        count: 2,
        root: 0.15,
        twist: Twist::Linear(Radians::new(0.0)),
        section: naca_0012(),
        slope: measured_slope(Meters::new(0.535), Meters::new(0.101)),
        induced: MEASURED_INDUCED,
    };
    let base = light(Hub::Teetering);
    let mut rotor = Rotor { blade, pitch_flap: 1.0, stop: Radians::new(0.15), tip: super::tip_factor(2, 0.01), ..base };
    rotor.inertia = KilogramMetersSquared::new(rotor.lock(KilogramsPerCubicMeter::new(1.225)) / 4.0);
    let spin = 267.0;
    let motion = Motion { air: DVec3::new(0.25 * spin * 0.535, 0.0, 0.0), ..hover(spin) };
    let controls = collective(8.0_f64.to_radians());
    let mean = |rate: f64| {
        let mut state = State::new(&rotor);
        let (mut t, mut sum, mut n) = (0.0, 0.0, 0.0);
        while t < 0.5 + 40.0 * TAU / spin {
            let force = state.step(&rotor, &motion, &controls, Seconds::new(1.0 / rate)).force;
            t += 1.0 / rate;
            if t > 0.5 {
                (sum, n) = (sum + force.z, n + 1.0);
            }
        }
        sum / n
    };
    let (coarse, fine) = (mean(240.0), mean(48_000.0));
    assert!((coarse / fine - 1.0).abs() < 0.02, "{coarse} N at 240 Hz against {fine} N at 48 kHz");
}

/// Steady vertical autorotation by hand: the rotor of [`hover_by_hand`] (uniform inflow, small angles) turns with no
/// torque on its shaft when its induced torque `λ C_T` pays its profile torque `σ C_d0 (1 − r₀⁴) / 8` (Leishman 2006
/// §2.10 and §5.4), so `λ = −σ C_d0 (1 − r₀⁴) / (8 C_T)` and `C_T = k (θ_t − λ)`, `k = σ a (1 − r₀²) / 4`; and the
/// through-flow is the descent plus the vortex ring curve's induced velocity, `λ = λ_c + λ_h v(λ_c / λ_h)`. With
/// `θ_t` = 0.05: `C_T` = 0.004 831, `λ` = −0.012 93 and a descent of 1.846 `v_h`. At that descent the model's thrust
/// is within 0.1 % and its shaft torque within 1 % of the profile torque from zero (0.016 % and 0.25 %).
#[test]
fn steady_vertical_autorotation_by_hand() {
    let count = 4;
    let blade = Blade {
        radius: Meters::new(1.0),
        chord: Meters::new(0.05 * PI / f64::from(count)),
        count,
        root: 0.15,
        twist: Twist::Ideal,
        section: Section { lift_max: 9.0, lift_min: -9.0, ..Section::thin(0.01) },
        slope: 1.0,
        induced: 1.0,
    };
    let rotor = Rotor { blade, tip: 1.0, ..light(Hub::Rigid) };
    let (theta, spin, r0) = (0.05, 100.0, 0.15_f64);
    let k = 0.05 * 2.0 * PI * (1.0 - r0 * r0) / 4.0;
    let profile = 0.05 * 0.01 * (1.0 - r0.powi(4)) / 8.0;
    let ct = 0.5 * (k * theta + (k * k * theta * theta + 4.0 * k * profile).sqrt());
    let through = -profile / ct;
    let lambda_h = (0.5 * ct).sqrt();
    let (mut low, mut high) = (-2.0, -1.772);
    for _ in 0..60 {
        let x = 0.5 * (low + high);
        if x + crate::wake::induced(x) < through / lambda_h {
            low = x;
        } else {
            high = x;
        }
    }
    let descent = 0.5 * (low + high) * lambda_h * spin;
    let air = DVec3::new(0.0, 0.0, -descent);
    let motion = Motion { air, sound: MetersPerSecond::new(1.0e9), ..hover(spin) };
    let mut state = State::new(&rotor);
    let (mut thrust, mut torque, mut n) = (0.0, 0.0, 0.0);
    let mut t = 0.0;
    while t < 6.0 {
        let w = state.step(&rotor, &motion, &collective(theta / 0.75), Seconds::new(RATE));
        t += RATE;
        if t > 5.0 {
            thrust += w.force.z;
            torque += w.moment.z;
            n += 1.0;
        }
    }
    let q = 1.225 * PI * spin * spin;
    let (measured_ct, measured_cq) = (thrust / n / q, -torque / n / q);
    assert!((measured_ct / ct - 1.0).abs() < 1.0e-3, "C_T {measured_ct}, by hand {ct}");
    assert!(measured_cq.abs() < 0.01 * profile, "C_Q {measured_cq}, profile {profile}");
}

/// The vortex ring's roughness: the rotor of [`hover_by_hand`] descending at its hover inflow, deep in the ring, shakes
/// its thrust with the root mean square of the mean of three unit sines, `√(3/2) / 3`, times 15 % of the mean thrust
/// and the ring's depth there (at 0.93 `v_h`, within 5 % over 20 s; 0.7 %); descending 2.2 times as fast, 1.65 `v_h`,
/// outside the ring's core, its thrust is steady.
#[test]
fn the_vortex_ring_shakes_the_thrust_and_only_there() {
    let blade = Blade {
        radius: Meters::new(1.0),
        chord: Meters::new(0.05 * PI / 4.0),
        count: 4,
        root: 0.15,
        twist: Twist::Ideal,
        section: Section { lift_max: 9.0, lift_min: -9.0, ..Section::thin(0.01) },
        slope: 1.0,
        induced: 1.0,
    };
    let rotor = Rotor { blade, tip: 1.0, ..light(Hub::Rigid) };
    let spin = 100.0;
    let shake = |descent: f64| {
        let motion = Motion { air: DVec3::Z * descent, sound: MetersPerSecond::new(1.0e9), ..hover(spin) };
        let mut state = State::new(&rotor);
        let (mut thrusts, mut n) = (Vec::new(), 0.0);
        run(&mut state, &rotor, &motion, &collective(0.05 / 0.75), 25.0, |t, _, f| {
            if t > 5.0 {
                thrusts.push(f.z);
                n += 1.0;
            }
        });
        let mean = thrusts.iter().sum::<f64>() / n;
        let rms = (thrusts.iter().map(|t| (t - mean) * (t - mean)).sum::<f64>() / n).sqrt();
        let hover = (0.5 * mean / (1.225 * PI * spin * spin)).sqrt();
        (mean, rms, -descent / spin / hover)
    };
    let (mean, rms, x) = shake(2.85);
    let expected = (1.5_f64).sqrt() / 3.0 * super::rough::THRUST * crate::wake::depth(x, 0.0) * mean;
    assert!(x > -1.0 && (rms / expected - 1.0).abs() < 0.05, "{rms} N, expected {expected} at {x}");
    let (mean, rms, x) = shake(2.2 * 2.85);
    assert!(rms < 1.0e-6 * mean, "{rms} N at {x}");
}

/// A flap spring pushes back on the hub (Newton's third law): a still articulated rotor with its first blade, at the
/// hub's aft, held 0.1 rad up against 2 kN·m/rad and no air to speak of, lifts the hub's aft side with 200 N·m, less
/// the 0.03 % the blade has sprung back by the middle of a 0.1 ms step.
#[test]
fn a_flap_spring_pushes_on_the_hub() {
    let base = light(Hub::Articulated);
    let rotor = Rotor { spring: NewtonMetersPerRadian::new(2_000.0), precone: Radians::new(0.0), ..base };
    let mut state = State::new(&rotor);
    state.flaps[0].angle = 0.1;
    let motion = Motion { density: KilogramsPerCubicMeter::new(1e-12), ..hover(0.0) };
    let moment = state.step(&rotor, &motion, &collective(0.0), Seconds::new(1e-4)).moment;
    assert!((moment - DVec3::NEG_Y * 200.0).length() < 0.2, "{moment}");
}

/// Four blades hinged 5 % of the radius out flap `√(1 + 3e / 2(1 − e))` = 1.0387 times a turn in no air (§4.4), and four on
/// a hingeless hub's spring as its own formula has it, 1.12.
#[test]
fn a_hinge_off_the_shaft_stiffens_the_flap() {
    let turning = Motion { density: KilogramsPerCubicMeter::new(1e-9), ..hover(55.5) };
    let hinged = Rotor { hinge: Meters::new(0.05 * 3.85), ..light(Hub::Articulated) };
    let sprung = 0.175_4 * hinged.inertia.value() * 55.5 * 55.5;
    let hingeless = Rotor { spring: NewtonMetersPerRadian::new(sprung), ..hinged };
    for (rotor, want) in [(hinged, 1.0387), (hingeless, 1.12)] {
        assert!((rotor.flap_frequency(turning.spin) - want).abs() < 2e-4, "{}", rotor.flap_frequency(turning.spin));
        let mut state = State::new(&rotor);
        state.flaps[0].angle = 0.02;
        // Ten falls through nothing, each found between two steps.
        let (mut last, mut falls) = (0.02, Vec::new());
        run(&mut state, &rotor, &turning, &collective(0.0), 1.5, |t, s, _| {
            let now = s.flaps[0].angle;
            if last > 0.0 && now <= 0.0 {
                falls.push(t - RATE * now / (now - last));
            }
            last = now;
        });
        let turns = (falls[10] - falls[0]) * 55.5 / core::f64::consts::TAU / 10.0;
        println!("flaps {:.4} times a turn, {want}", 1.0 / turns);
        assert!((1.0 / turns - want).abs() < 2e-3, "{} against {want}", 1.0 / turns);
    }
}

/// What a hinge off the shaft gives the hub: with cyclic pitch in the hover the disc tilts by `β₁`, and its blades' pull
/// turns the hub by `N_b/2 · I Ω² (ν² − 1) β₁` (Johnson 2013, §5.4: from the hinge's own shear less the lift's `e` part of
/// it, some `e/0.7 R` more). Hinged on the shaft the same disc gives it only its own drag's torque, tilted.
#[test]
fn a_tilted_disc_turns_a_hub_whose_hinges_are_off_the_shaft() {
    let motion = hover(55.5);
    let base = light(Hub::Articulated);
    let blade = Blade { count: 4, ..base.blade };
    let tilted = |hinge: f64| {
        let rotor = Rotor { blade, hinge: Meters::new(hinge * 3.85), ..base };
        let mut state = State::new(&rotor);
        let controls = Controls { sine: Radians::new(0.05), ..collective(0.12) };
        run(&mut state, &rotor, &motion, &controls, 4.0, |_, _, _| {});
        // A whole number of turns' means: the hub's moment across its axes and the flap's first harmonics.
        let (mut moment, mut sine, mut cosine, mut n) = (DVec3::ZERO, 0.0, 0.0, 0.0);
        for _ in 0..272 {
            moment += state.step(&rotor, &motion, &controls, Seconds::new(RATE)).moment;
            let (s, c) = det::sin_cos(state.azimuth.value());
            sine += 2.0 * s * state.flaps[0].angle;
            cosine += 2.0 * c * state.flaps[0].angle;
            n += 1.0;
        }
        let (moment, tilt) = (moment / n, det::hypot(sine, cosine) / n);
        let formula = 2.0 * rotor.inertia.value() * 55.5 * 55.5 * rotor.lead() * tilt;
        println!(
            "hinge {hinge}: tilt {tilt:.4}, moment {:.1} N·m, the formula's {formula:.1}",
            det::hypot(moment.x, moment.y)
        );
        (tilt, det::hypot(moment.x, moment.y), formula)
    };
    let (tilt, moment, _) = tilted(0.0);
    assert!((tilt - 0.05).abs() < 2e-3 && moment < 80.0, "{tilt} {moment}");
    let (tilt, moment, formula) = tilted(0.05);
    assert!(tilt > 0.03 && (1.0..1.12).contains(&(moment / formula)), "{tilt}: {moment} against {formula}");
}

/// A hovering rotor whose blades can't flap, pitched unevenly by its cyclic and the inflow over its disc uneven with it, drifts a centimetre a second one way and then the other. The wind's
/// azimuth goes half way round in the one step, and nothing that the rotor feels does: its hub's moment and its thrust go on as they were.
#[test]
fn a_hovering_rotors_inflow_stands_when_its_drift_turns_round() {
    let rotor = light(Hub::Rigid);
    let controls = Controls { sine: Radians::new(0.05), ..collective(0.12) };
    let drifts = |way: DVec3| Motion { air: way * 0.01, ..hover(55.5) };
    let mut state = State::new(&rotor);
    run(&mut state, &rotor, &drifts(DVec3::X), &controls, 4.0, |_, _, _| {});
    let uneven = det::hypot(state.inflow.states[1], state.inflow.states[2]) / state.inflow.states[0];
    let mut on = state.clone();
    for way in [DVec3::NEG_X, DVec3::Y, DVec3::new(-0.6, -0.8, 0.0), DVec3::X] {
        for _ in 0..5 {
            let [same, turned] = [(&mut on, DVec3::X), (&mut state, way)]
                .map(|(s, way)| s.step(&rotor, &drifts(way), &controls, Seconds::new(RATE)));
            let (force, moment) = ((same.force - turned.force).length(), (same.moment - turned.moment).length());
            assert!(force < 2e-3 * same.force.length(), "{way}: {turned:?} against {same:?}");
            assert!(moment < 5e-3 * same.moment.length(), "{way}: {turned:?} against {same:?}");
        }
    }
    assert!(uneven > 0.05, "{uneven}");
}
