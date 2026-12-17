//! The soft step on a share of a row's mass.

use super::Soft;

/// A contact's spring `k = s m ω²` and damper `c = 2 ζ s m ω` on the share `s` of a row's mass `m`, met by the whole
/// `m`, is Catto's soft constraint for that `k` and `c` ("Soft constraints: reinventing the spring", GDC 2011): the
/// compliance `γ = 1 / (h (c + h k))` and the bias rate `k / (c + h k)`, so the update `Δλ = −m (J v + b + γ λ) / (1 +
/// m γ)` scales the mass by `1 / (1 + m γ)` and the impulse by `m γ / (1 + m γ)`. At `s = 1` it is the soft step as
/// it was.
#[test]
fn a_soft_step_on_a_share_of_its_mass_is_cattos_spring_on_that_share() {
    let (hertz, zeta, h, m) = (30.0, 10.0, 1.0 / 240.0, 970.0);
    let omega = core::f64::consts::TAU * hertz;
    let whole = Soft::new(hertz, zeta, h);
    for s in [1.0, 0.5, 0.045, 1e-6, 0.0] {
        let soft = whole.shared(s);
        let (k, c) = (s * m * omega * omega, 2.0 * zeta * s * m * omega);
        let m_gamma = if s > 0.0 { m / (h * (c + h * k)) } else { f64::INFINITY };
        let (mass_scale, impulse_scale) =
            if m_gamma.is_finite() { (1.0 / (1.0 + m_gamma), m_gamma / (1.0 + m_gamma)) } else { (0.0, 1.0) };
        assert!((soft.mass_scale - mass_scale).abs() < 1e-12, "share {s}: mass scale {}", soft.mass_scale);
        assert!((soft.impulse_scale - impulse_scale).abs() < 1e-12, "share {s}: impulse scale {}", soft.impulse_scale);
        let rate = omega * omega / (2.0 * zeta * omega + h * omega * omega);
        assert!((soft.bias_rate - rate).abs() < 1e-9 * rate, "share {s}: bias rate {}", soft.bias_rate);
    }
}
