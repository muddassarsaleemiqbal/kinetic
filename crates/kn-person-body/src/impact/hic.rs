//! The Head Injury Criterion over a 15 ms window (NHTSA, FMVSS 208, S6.2; SAE J885):
//!
//! ```text
//! HIC₁₅ = max over t₂ − t₁ ≤ 15 ms of (t₂ − t₁) · [ (1 / (t₂ − t₁)) ∫ a(t)/g dt ]^2.5
//! ```

use kn_math::det;
use kn_units::Seconds;

/// The window: 15 ms.
pub const WINDOW: Seconds = Seconds::new(0.015);

/// The half-sine pulse's constant: a pulse `A sin(π t / T)` (in g) no longer than the window has
/// `HIC₁₅ = HALF_SINE · T · A^2.5`, its best window the middle 67 % of the pulse. Found by maximising
/// `(b − a) [(cos πa − cos πb) / (π (b − a))]^2.5` over `0 ≤ a < b ≤ 1` (a check in this module's tests).
pub const HALF_SINE: f64 = 0.414_645_6;

/// The share of a half-sine pulse its best window spans: 0.67, from 16.5 % to 83.5 % of it.
pub const HALF_SINE_SPAN: f64 = 0.67;

/// `HIC₁₅` of the resultant acceleration `accel` (in g, one sample every `dt`, integrated by the trapezoid rule).
/// Zero for fewer than two samples or a step that is not positive.
#[must_use]
pub fn hic15(accel: &[f64], dt: Seconds) -> f64 {
    let h = dt.value();
    if h.is_nan() || h <= 0.0 || accel.len() < 2 {
        return 0.0;
    }
    // The running integral of a/g at each sample.
    let mut prefix = Vec::with_capacity(accel.len());
    let mut sum = 0.0;
    let mut last: Option<f64> = None;
    for a in accel {
        if let Some(p) = last {
            sum += 0.5 * (p + a) * h;
        }
        prefix.push(sum);
        last = Some(*a);
    }
    let span = WINDOW.value() * (1.0 + 1e-12);
    let mut best: f64 = 0.0;
    for (i, start) in prefix.iter().enumerate() {
        let mut width = 0.0;
        for end in prefix.iter().skip(i + 1) {
            width += h;
            if width > span {
                break;
            }
            let mean = (end - start) / width;
            if mean > 0.0 {
                best = det::max(best, width * det::pow(mean, 2.5));
            }
        }
    }
    best
}
