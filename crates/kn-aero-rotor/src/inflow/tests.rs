//! Pitt and Peters against hand calculations: momentum's hover inflow and time constant, Glauert's fore-and-aft
//! gradient in forward flight, and the vortex ring curve in descent.

use core::f64::consts::PI;

use super::{Inflow, MASS_HARMONIC, MASS_MEAN};
use crate::wake;

const THRUST: f64 = 0.006;

/// Runs the inflow under constant forcing for `tau` of rotor time in steps of `dtau`.
fn settle(inflow: &mut Inflow, forcing: [f64; 3], mu: f64, climb: f64, tau: f64, dtau: f64) {
    let mut time = 0.0;
    while time < tau - 0.5 * dtau {
        inflow.step(forcing, mu, climb, dtau);
        time += dtau;
    }
}

/// Hover: `2 λ₀² = C_T`, so `λ₀ = √(C_T / 2)` = 0.05477 for `C_T` = 0.006, to 1e-6.
#[test]
fn hover_inflow_is_momentum() {
    let mut inflow = Inflow::default();
    settle(&mut inflow, [THRUST, 0.0, 0.0], 0.0, 0.0, 200.0, 0.05);
    let expected = (0.5 * THRUST).sqrt();
    assert!((inflow.states[0] - expected).abs() < 1.0e-6, "{inflow:?}");
    assert!(inflow.states[1].abs() < 1.0e-12 && inflow.states[2].abs() < 1.0e-12);
}

/// The linear time constant about hover is `M₁₁ / (4 λ₀)` (Peters and HaQuang 1988): a 1 % step in thrust closes
/// to within `e⁻¹` of its gap after that long, to 1 % of the time constant.
#[test]
fn hover_time_constant() {
    let base = (0.5 * THRUST).sqrt();
    let mut inflow = Inflow { states: [base, 0.0, 0.0] };
    let target = (0.5 * THRUST * 1.01).sqrt();
    let tau = MASS_MEAN / (4.0 * base);
    let dtau = tau / 2000.0;
    settle(&mut inflow, [THRUST * 1.01, 0.0, 0.0], 0.0, 0.0, tau, dtau);
    let closed = (inflow.states[0] - base) / (target - base);
    let expected = 1.0 - (-1.0_f64).exp();
    // A 1 % error in the time constant moves `closed` by about e⁻¹ × 0.01 = 0.0037.
    assert!((closed - expected).abs() < 0.0037, "closed {closed}, expected {expected}");
}

/// Forward flight at `μ` = 0.2 and a climb inflow of 0.01: `λ₀ = C_T / 2V_T` and Glauert's
/// `λ_1c = (15π/32) tan(χ/2) λ₀` (Pitt and Peters 1981; Leishman 2006 §3.4.2), `χ = atan(μ / λ)`, to 1e-6.
#[test]
fn forward_flight_gradient_is_glauert() {
    let (mu, climb) = (0.2, 0.01);
    let mut inflow = Inflow::default();
    settle(&mut inflow, [THRUST, 0.0, 0.0], mu, climb, 400.0, 0.05);
    let [l0, ls, lc] = inflow.states;
    let through = climb + l0;
    let total = (mu * mu + through * through).sqrt();
    assert!((2.0 * total * l0 - THRUST).abs() < 1.0e-8, "{inflow:?}");
    let chi = (mu / through).atan();
    let glauert = 15.0 * PI / 32.0 * (0.5 * chi).tan() * l0;
    assert!((lc - glauert).abs() < 1.0e-6, "λ_1c {lc}, Glauert {glauert}");
    assert!(ls.abs() < 1.0e-12);
}

/// A lateral first moment in hover settles at `λ_1s = 2 F / V_m` with `V_m = 2 λ₀`, and with `M₂₂` as its mass.
#[test]
fn lateral_moment_in_hover() {
    let base = (0.5 * THRUST).sqrt();
    let mut inflow = Inflow { states: [base, 0.0, 0.0] };
    let moment = 1.0e-4;
    settle(&mut inflow, [THRUST, moment, 0.0], 0.0, 0.0, 200.0, 0.05);
    let expected = 2.0 * moment / (2.0 * base);
    assert!((inflow.states[1] - expected).abs() < 1.0e-9, "{inflow:?}");
    // Its time constant is M₂₂ / (V_m / 2) = M₂₂ / λ₀.
    let mut fresh = Inflow { states: [base, 0.0, 0.0] };
    let tau = MASS_HARMONIC / base;
    settle(&mut fresh, [THRUST, moment, 0.0], 0.0, 0.0, tau, tau / 2000.0);
    let closed = fresh.states[1] / expected;
    assert!((closed - (1.0 - (-1.0_f64).exp())).abs() < 1.0e-3, "closed {closed}");
}

/// In vertical descent at `λ_c = −λ_h` the mean settles on the vortex ring curve, `λ₀ = λ_h v(−1)`, to 1e-6.
#[test]
fn descent_follows_the_vortex_ring_curve() {
    let hover = (0.5 * THRUST).sqrt();
    let mut inflow = Inflow { states: [hover, 0.0, 0.0] };
    settle(&mut inflow, [THRUST, 0.0, 0.0], 0.0, -hover, 400.0, 0.05);
    let expected = hover * wake::induced(-1.0);
    assert!((inflow.states[0] - expected).abs() < 1.0e-6, "{inflow:?} against {expected}");
}

/// Past `μ` = 1.2 the forcing is gone and the states decay.
#[test]
fn forcing_fades_in_reversed_flow() {
    let mut inflow = Inflow { states: [0.05, 0.01, 0.01] };
    settle(&mut inflow, [THRUST, 1.0e-3, 1.0e-3], 1.5, 0.0, 50.0, 0.05);
    assert!(inflow.states.iter().all(|s| s.abs() < 1.0e-9), "{inflow:?}");
}
