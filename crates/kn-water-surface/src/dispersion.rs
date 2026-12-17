//! Linear (Airy) wave dispersion (Dean and Dalrymple, *Water Wave Mechanics for Engineers and Scientists*, 1991,
//! §3.4; DNV-RP-C205 §3.2.2): `ω² = g k tanh(k h)`, deep water `ω² = g k`. The inverse, the wavenumber of a frequency,
//! is solved by Newton's method from the larger of the deep and shallow limits, which brackets the root from above.

use kn_units::{Meters, MetersPerSecond, RadiansPerMeter, RadiansPerSecond};

/// Standard gravity, m/s².
pub const GRAVITY: f64 = 9.806_65;
/// The most Newton steps taken; the root is found to round-off in under ten.
const STEPS: usize = 60;

/// `k h`, or `None` in deep water (no depth, or deeper than any wave of `k` feels).
fn depth_term(k: f64, depth: Option<Meters>) -> Option<f64> {
    depth.map(|h| k * kn_math::det::max(h.value(), 1e-6)).filter(|kh| *kh < 20.0)
}

/// The angular frequency of a wave of wavenumber `k` in water `depth` deep (`None`: deep).
#[must_use]
pub fn frequency(k: RadiansPerMeter, depth: Option<Meters>) -> RadiansPerSecond {
    let k = kn_math::det::max(k.value(), 0.0);
    let t = depth_term(k, depth).map_or(1.0, kn_math::det::tanh);
    RadiansPerSecond::new(kn_math::det::sqrt(GRAVITY * k * t))
}

/// The group speed `dω/dk = (ω / 2k)(1 + 2kh / sinh 2kh)` of a wave of wavenumber `k`.
#[must_use]
pub fn group_speed(k: RadiansPerMeter, depth: Option<Meters>) -> MetersPerSecond {
    let kv = k.value();
    if kv <= 0.0 {
        return depth.map_or(MetersPerSecond::ZERO, |h| {
            MetersPerSecond::new(kn_math::det::sqrt(GRAVITY * kn_math::det::max(h.value(), 0.0)))
        });
    }
    let omega = frequency(k, depth).value();
    let shoal = depth_term(kv, depth).map_or(1.0, |kh| {
        let t = kn_math::det::tanh(kh);
        1.0 + kh * (1.0 - t * t) / t
    });
    MetersPerSecond::new(omega / (2.0 * kv) * shoal)
}

/// The wavenumber of a wave of angular frequency `omega` in water `depth` deep (`None`: deep).
#[must_use]
pub fn wavenumber(omega: RadiansPerSecond, depth: Option<Meters>) -> RadiansPerMeter {
    let w = kn_math::det::max(omega.value(), 0.0);
    let deep = w * w / GRAVITY;
    let Some(h) = depth.map(|h| kn_math::det::max(h.value(), 1e-6)) else {
        return RadiansPerMeter::new(deep);
    };
    let mut k = kn_math::det::max(deep, w / kn_math::det::sqrt(GRAVITY * h));
    for _ in 0..STEPS {
        let t = kn_math::det::tanh(k * h);
        let f = GRAVITY * k * t - w * w;
        let slope = GRAVITY * (t + k * h * (1.0 - t * t));
        if slope <= 0.0 {
            break;
        }
        let next = k - f / slope;
        if (next - k).abs() <= 1e-15 * k {
            k = next;
            break;
        }
        k = next;
    }
    RadiansPerMeter::new(k)
}

#[cfg(test)]
mod tests;
