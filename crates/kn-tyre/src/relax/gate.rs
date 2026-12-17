//! The relaxation's transport gate (`tyres.md` §2.4, pre-validation 2026-12-12): material that rolls out of the
//! patch and back in re-enters with its strain, so only net transport over the last contact length relaxes it.
//!
//! ```text
//! s ← clamp(s + h ω r_e, ±2a),   V_r = |ω r_e| · smoothstep(|s| / 2a)
//! ```
//!
//! A braked car rocked on a slope pitches its locked wheels back and forth; relaxing at `|v_x|` crept 1.8 mm/min in
//! the prototype, at `|ω r_e|` 1.6, with the gate 0.02 (`docs/research/prevalidate-tyres-tracks.md` §2.2).

use kn_units::{Meters, MetersPerSecond, Seconds};

/// The gated transport speed `V_r` for a step of `step` at rolling speed `rolling` (`ω r_e`), and the net transport
/// after it, from `transport` before, over a patch of half-length `half_length`.
#[must_use]
pub fn transport(
    transport: Meters,
    rolling: MetersPerSecond,
    half_length: Meters,
    step: Seconds,
) -> (MetersPerSecond, Meters) {
    let span = 2.0 * half_length.value();
    let v = rolling.value();
    if span.is_nan() || span <= 0.0 || !v.is_finite() {
        return (MetersPerSecond::new(0.0), Meters::new(0.0));
    }
    let s = (transport.value() + step.value() * v).clamp(-span, span);
    let t = s.abs() / span;
    let w = t * t * (3.0 - 2.0 * t);
    (MetersPerSecond::new(v.abs() * w), Meters::new(s))
}
