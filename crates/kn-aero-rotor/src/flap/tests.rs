//! The flap's step against closed-form solutions of the damped oscillator, one for each branch.

use core::f64::consts::PI;

use super::Propagator;

const TIGHT: f64 = 1.0e-12;

fn close(actual: (f64, f64), expected: (f64, f64), tolerance: f64) {
    assert!(
        (actual.0 - expected.0).abs() < tolerance && (actual.1 - expected.1).abs() < tolerance,
        "{actual:?} against {expected:?}"
    );
}

/// Undamped, `ω` = 2, a quarter period `t = π/4` from `x = 1`: `x = cos 2t = 0`, `ẋ = −2 sin 2t = −2`.
#[test]
fn undamped_quarter_period() {
    close(Propagator::new(0.0, 4.0, 0.25 * PI).apply(1.0, 0.0, 0.0), (0.0, -2.0), TIGHT);
}

/// Underdamped, `c` = 0.4, `ω²` = 4.04, so `a = −0.2` and `d = 2`; from `x = 1` at `t = π/4`:
/// `x = e^{−0.2t}(cos 2t + 0.1 sin 2t) = 0.1 e^{−π/20}`, `ẋ = −e^{−0.2t} ω² sin(2t)/2 = −2.02 e^{−π/20}`.
#[test]
fn underdamped_decay() {
    let e = (-PI / 20.0).exp();
    close(Propagator::new(0.4, 4.04, 0.25 * PI).apply(1.0, 0.0, 0.0), (0.1 * e, -2.02 * e), TIGHT);
}

/// Critically damped, `c = 2ω`, `ω` = 1: `x = (1 + t) e^{−t}`, `ẋ = −t e^{−t}` from `x = 1`; at `t` = 1.5.
#[test]
fn critically_damped() {
    let e = (-1.5_f64).exp();
    close(Propagator::new(2.0, 1.0, 1.5).apply(1.0, 0.0, 0.0), (2.5 * e, -1.5 * e), TIGHT);
}

/// Overdamped, `c` = 5, `ω²` = 4, roots −1 and −4: `x = (4e^{−t} − e^{−4t})/3`, `ẋ = (4/3)(e^{−4t} − e^{−t})`.
#[test]
fn overdamped() {
    let t = 0.7_f64;
    let (one, four) = ((-t).exp(), (-4.0 * t).exp());
    let expected = ((4.0 * one - four) / 3.0, 4.0 / 3.0 * (four - one));
    close(Propagator::new(5.0, 4.0, t).apply(1.0, 0.0, 0.0), expected, TIGHT);
}

/// Forced from rest: the response closes on `g / ω²` as `1 − x_free`, here undamped at a half period, `x = 2g/ω²`.
#[test]
fn forced_from_rest() {
    close(Propagator::new(0.0, 4.0, 0.5 * PI).apply(0.0, 0.0, 3.0), (1.5, 0.0), TIGHT);
    // At rest on its forced equilibrium, a damped flap stays there.
    close(Propagator::new(0.4, 4.04, 0.3).apply(0.5, 0.0, 2.02), (0.5, 0.0), TIGHT);
}

/// No stiffness, the Taylor branch: free fall `x = x₀ + v₀ t + g t²/2` with no damping, and with `c` = 1 and
/// `t` = 3 (six pieces), `ẋ = v₀ e^{−t} + g (1 − e^{−t})`, `x = x₀ + v₀ (1 − e^{−t}) + g (t − 1 + e^{−t})`.
#[test]
fn no_stiffness_uses_the_series() {
    close(Propagator::new(0.0, 0.0, 2.0).apply(1.0, 0.5, 3.0), (8.0, 6.5), TIGHT);
    let e = (-3.0_f64).exp();
    let expected = (1.0 + 0.5 * (1.0 - e) + 3.0 * (2.0 + e), 0.5 * e + 3.0 * (1.0 - e));
    close(Propagator::new(1.0, 0.0, 3.0).apply(1.0, 0.5, 3.0), expected, 1.0e-11);
}

/// The two branches meet: just below and just above the switch at `ω² t²` = 1e-4 the step moves by no more than the
/// change of system does, to first order in `ω²`.
#[test]
fn branches_meet_at_the_switch() {
    let (below, above) = (0.99e-4, 1.01e-4);
    let a = Propagator::new(0.3, below, 1.0).apply(1.0, 0.5, 2.0);
    let b = Propagator::new(0.3, above, 1.0).apply(1.0, 0.5, 2.0);
    let c = Propagator::new(0.3, above + (above - below), 1.0).apply(1.0, 0.5, 2.0);
    // b − a should equal c − b to second order in the step of ω², about 1e-12 here.
    close((b.0 - a.0, b.1 - a.1), (c.0 - b.0, c.1 - b.1), 1.0e-10);
}
