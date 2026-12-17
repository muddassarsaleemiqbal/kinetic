//! The von Kármán energy spectrum (von Kármán 1948; MIL-HDBK-1797 §4.7.3.2; Mann 1998 eq. 2), normalised to unit
//! variance per component: `E(k) = (55/9) c L_vk (L_vk k)⁴ / (1 + (L_vk k)²)^(17/6)` with
//! `c = Γ(5/6) / (√π Γ(1/3))`, so `∫ E dk = 3/2`; `L_vk = L Γ(1/3) / (√π Γ(5/6)) ≈ 1.339 L` for integral scale `L`.

/// The von Kármán length `L_vk` for integral scale `l`.
#[must_use]
pub fn von_karman_length(l: f64) -> f64 {
    l * libm::tgamma(1.0 / 3.0) / (kn_math::det::sqrt(core::f64::consts::PI) * libm::tgamma(5.0 / 6.0))
}

/// The energy spectrum `E(k)` for integral scale `l`, unit variance per component, m³/s² per rad/m.
#[must_use]
pub fn von_karman(k: f64, l: f64) -> f64 {
    let lvk = von_karman_length(l);
    let c = libm::tgamma(5.0 / 6.0) / (kn_math::det::sqrt(core::f64::consts::PI) * libm::tgamma(1.0 / 3.0));
    let x = lvk * k;
    let x2 = x * x;
    55.0 / 9.0 * c * lvk * x2 * x2 / kn_math::det::pow(1.0 + x2, 17.0 / 6.0)
}
