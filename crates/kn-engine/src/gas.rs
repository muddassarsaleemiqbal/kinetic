//! The working gas: one ideal gas with a specific heat linear in temperature, and compressible orifice flow.
//!
//! - **Specific heat.** `c_v(T) = a + k T`, so the sensible internal energy `u(T) = a T + ½ k T²` is exact and the
//!   cycle's energy update is a quadratic in `T` (`combustion::cycle`). Air's `c_v` is 718 J/(kg·K) at 300 K (Incropera
//!   & DeWitt 2007, Table A.4). The slope `k` = 0.20 J/(kg·K²) lies between air's (0.14 from 300 to 2,000 K, same table)
//!   and stoichiometric combustion products' (Heywood 2018, §4.7 and Fig. 4.10, read as about 0.25): an estimate for a
//!   lean diesel charge, one gas for burned and unburned alike. `R` = 287 J/(kg·K).
//! - **Orifice flow** (Heywood 2018, Appendix C, eqs. C.8–C.9): for upstream `(p_u, T_u)` and downstream `p_d`,
//!   `ṁ = C_d A p_u / √(R T_u) · Ψ(p_d/p_u, γ)`, choked below the critical ratio. Within 100 Pa of zero difference
//!   `Ψ` runs linear in the difference (`machines-engines.md` §2.2), so `∂ṁ/∂p` stays bounded at zero flow.

use kn_math::det;

/// Gas constant of air and of the products, J/(kg·K).
pub const R: f64 = 287.0;
/// `c_v` at 0 K of the linear law, J/(kg·K) (718 at 300 K).
const CV_A: f64 = 658.0;
/// `c_v`'s slope with temperature, J/(kg·K²).
const CV_K: f64 = 0.20;
/// Constant-pressure specific heat for the mean-value flows (air and exhaust at their working temperatures), J/(kg·K):
/// air at 300–400 K, 1,007–1,014 (Incropera & DeWitt 2007, Table A.4).
pub const CP_AIR: f64 = 1010.0;
/// Exhaust's constant-pressure specific heat at 600–900 K, J/(kg·K): air's 1,051–1,121 (same table), raised for
/// the products' water and CO₂ (an estimate).
pub const CP_EXHAUST: f64 = 1120.0;
/// `γ` of air for the compressor and the orifices.
pub const GAMMA_AIR: f64 = 1.4;
/// `γ` of exhaust at the turbine (`CP_EXHAUST / (CP_EXHAUST − R)`).
pub const GAMMA_EXHAUST: f64 = CP_EXHAUST / (CP_EXHAUST - R);
/// The linear knee of orifice flow near zero pressure difference, Pa.
const KNEE: f64 = 100.0;
/// A ratio of pressures below which every gas of a `γ` below the second chokes: the critical ratio `(2/(γ+1))^(γ/(γ−1))` falls
/// from 0.61 at 1 to 0.487 at 1.667, a gas of single atoms.
const CHOKED: (f64, f64) = (0.48, 1.667);
/// The least and the greatest `γ` that [`SONIC`] is made for: a cylinder's gas has 1.23 at 3,000 K and 1.41 at 200 K.
const WORKING: (f64, f64) = (1.15, 1.45);
/// `√(γ (2/(γ+1))^((γ+1)/(γ−1)))`, the flow function where the gas chokes, as a polynomial in `γ − 1.3`: the interpolation at eight
/// Chebyshev points of [`WORKING`], within 5 × 10⁻¹² of it. What leaks past a piston chokes for most of a cycle.
const SONIC: [f64; 8] = [
    0.667_262_351_243_707_4,
    0.180_734_139_161_290_55,
    -0.062_975_000_429_606_02,
    0.026_660_942_892_053_886,
    -0.012_838_090_588_851_157,
    0.006_774_563_921_455_226,
    -0.003_885_993_524_832_053,
    0.002_306_659_802_452_302,
];

/// `c_v(T)`, J/(kg·K).
#[must_use]
pub fn cv(t: f64) -> f64 {
    CV_A + CV_K * t
}

/// Sensible internal energy `u(T) = ∫₀ᵀ c_v dT`, J/kg.
#[must_use]
pub fn energy(t: f64) -> f64 {
    t * (CV_A + 0.5 * CV_K * t)
}

/// The temperature whose energy is `u`, J/kg (the positive root of `½ k T² + a T − u = 0`).
#[must_use]
pub fn temperature(u: f64) -> f64 {
    let disc = CV_A * CV_A + 2.0 * CV_K * u.max(0.0);
    2.0 * u.max(0.0) / (CV_A + det::sqrt(disc))
}

/// `γ(T) = 1 + R / c_v(T)`.
#[must_use]
pub fn gamma(t: f64) -> f64 {
    1.0 + R / cv(t)
}

/// The flow function `Ψ(Π, γ)` for `Π = p_d/p_u ∈ [0, 1]`: `√(2γ/(γ − 1) (Π^(2/γ) − Π^((γ+1)/γ)))`, and past the critical
/// ratio, where the gas is let through at its speed of sound, what it is there. By the one power `q = Π^(1/γ)`: the difference is
/// `q (q − Π)`, and `Π/q`, the gas's share of its warmth left, falls to `2/(γ + 1)` where it chokes (Heywood, *Internal
/// Combustion Engine Fundamentals*, appendix C).
fn psi(ratio: f64, gamma: f64) -> f64 {
    let least = 2.0 / (gamma + 1.0);
    let choked = || {
        if (WORKING.0..=WORKING.1).contains(&gamma) {
            return SONIC.iter().rev().fold(0.0, |sum, c| sum * (gamma - 1.3) + c);
        }
        det::sqrt(gamma * det::pow(least, (gamma + 1.0) / (gamma - 1.0)))
    };
    if ratio < CHOKED.0 && gamma < CHOKED.1 {
        return choked();
    }
    let q = det::pow(ratio, 1.0 / gamma);
    if ratio <= least * q { choked() } else { det::sqrt((2.0 * gamma / (gamma - 1.0) * q * (q - ratio)).max(0.0)) }
}

/// Mass flow through an orifice of effective area `area` (m², `C_d` included) from `(p_a, T_a)` to `(p_b, T_b)`,
/// positive from a to b, kg/s. The upstream side's temperature is used.
#[must_use]
pub fn orifice(area: f64, p_a: f64, t_a: f64, p_b: f64, t_b: f64, gamma: f64) -> f64 {
    if area <= 0.0 {
        return 0.0;
    }
    let (pu, tu, pd, sign) = if p_a >= p_b { (p_a, t_a, p_b, 1.0) } else { (p_b, t_b, p_a, -1.0) };
    if pu <= 0.0 || tu <= 0.0 {
        return 0.0;
    }
    let dp = pu - pd;
    let scale = area * pu / det::sqrt(R * tu);
    if dp < KNEE { sign * scale * psi((pu - KNEE) / pu, gamma) * dp / KNEE } else { sign * scale * psi(pd / pu, gamma) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn energy_and_temperature_invert() {
        for t in [200.0, 300.0, 800.0, 2500.0] {
            assert!((temperature(energy(t)) - t).abs() < 1e-9);
        }
        assert!((cv(300.0) - 718.0).abs() < 1e-9);
    }

    /// The one power gives what the three of the formula as it is printed give.
    #[test]
    fn the_flow_function_is_the_printed_one() {
        for gamma in [1.1, 1.15, 1.2, 1.3, 1.35, 1.4, 1.45, 1.66] {
            let critical = det::pow(2.0 / (gamma + 1.0), gamma / (gamma - 1.0));
            for k in 0..=1000 {
                let ratio = f64::from(k) / 1000.0;
                let at = ratio.max(critical);
                let (a, b) = (det::pow(at, 2.0 / gamma), det::pow(at, (gamma + 1.0) / gamma));
                let printed = det::sqrt((2.0 * gamma / (gamma - 1.0) * (a - b)).max(0.0));
                assert!(
                    (psi(ratio, gamma) - printed).abs() < 1e-11,
                    "{ratio} {gamma}: {} {printed}",
                    psi(ratio, gamma)
                );
            }
        }
    }

    #[test]
    fn orifice_flow_chokes_and_crosses_zero_smoothly() {
        let a = 1e-4;
        // Choked: ṁ = A p √(γ/(R T)) (2/(γ+1))^((γ+1)/(2(γ−1))) = 0.02334 kg/s at 1 bar, 300 K, 1 cm².
        let m = orifice(a, 1e5, 300.0, 0.3e5, 300.0, 1.4);
        assert!((m - 0.02334).abs() < 1e-5, "{m}");
        // Antisymmetric, continuous at the knee and through zero.
        assert!((orifice(a, 1e5, 300.0, 0.9e5, 300.0, 1.4) + orifice(a, 0.9e5, 300.0, 1e5, 300.0, 1.4)).abs() < 1e-15);
        let below = orifice(a, 1e5, 300.0, 1e5 - KNEE + 1e-6, 300.0, 1.4);
        let above = orifice(a, 1e5, 300.0, 1e5 - KNEE - 1e-6, 300.0, 1.4);
        assert!((below - above).abs() < 1e-9);
        assert_eq!(orifice(a, 1e5, 300.0, 1e5, 300.0, 1.4), 0.0);
    }
}
