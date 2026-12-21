//! The relaxation's transport gate (`tyres.md` §2.4, pre-validation 2026-12-12): material that rolls out of the
//! patch and back in re-enters with its strain, so only tread landing on ground the patch has not touched relaxes it.
//!
//! A brush element sticks to the ground point it lands on until it slides (Pacejka, *Tire and Vehicle Dynamics*,
//! 3rd ed., 2012, ch. 3, the brush model). Rolled back without sliding, an element lands on the very point it left, so
//! its strain returns with it. The gate keeps the stretch of ground the patch has touched, at most a contact length
//! `2a` long, and where the rim stands on it; only transport past either end of the stretch brings fresh tread in:
//!
//! ```text
//! p ← p + h ω r_e;   past an end: advance = how far past, the stretch grows (to 2a at most), p at that end
//! V_r = (advance / h) · smoothstep(width / 2a)
//! ```
//!
//! A wheel rolling one way sees what the first gate gave (`|ω r_e| · smoothstep(|s| / 2a)`, with `|s|` the stretch's
//! width). A braked car rocked on a slope pitches its locked wheels back and forth; relaxing at `|v_x|` crept 1.8
//! mm/min in the prototype, at `|ω r_e|` 1.6, with the first gate 0.02 (`docs/research/prevalidate-tyres-tracks.md`
//! §2.2). That gate still relaxed an element rocked back and forth about an offset, as the settling car's pitch left
//! the rear wheels, though it had landed back on ground it had touched; the stretch relaxes it only past the ground's
//! ends. The rocked car's creep did not come from here: it read the same with the relaxation switched off
//! (`docs/decisions.md` §283).

use kn_units::{Meters, MetersPerSecond, Seconds};

/// The stretch of ground the patch has touched since it last renewed, and where the rim stands on it.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Transport {
    /// Where the rim stands, from the stretch's back end: `0 ≤ at ≤ width`.
    pub at: Meters,
    /// The stretch's length, at most the contact length `2a`.
    pub width: Meters,
}

impl Transport {
    /// A patch fully renewed by rolling at `rolling` (`ω r_e`) over a patch of half-length `half_length`, at the end
    /// it rolls toward; at rest, nothing touched yet.
    #[must_use]
    pub fn rolled(rolling: MetersPerSecond, half_length: Meters) -> Self {
        let span = 2.0 * half_length.value();
        let r = rolling.value();
        if r.is_nan() || r == 0.0 || span.is_nan() || span <= 0.0 {
            return Self::default();
        }
        let at = if r > 0.0 { span } else { 0.0 };
        Self { at: Meters::new(at), width: Meters::new(span) }
    }
}

/// The gated transport speed `V_r` for a step of `step` at rolling speed `rolling` (`ω r_e`), and the stretch after
/// it, from `transport` before, over a patch of half-length `half_length`.
#[must_use]
pub fn transport(
    transport: Transport,
    rolling: MetersPerSecond,
    half_length: Meters,
    step: Seconds,
) -> (MetersPerSecond, Transport) {
    let span = 2.0 * half_length.value();
    let (v, h) = (rolling.value(), step.value());
    if span.is_nan() || span <= 0.0 || !v.is_finite() {
        return (MetersPerSecond::new(0.0), Transport::default());
    }
    if h.is_nan() || h <= 0.0 {
        return (MetersPerSecond::new(0.0), transport);
    }
    let width = transport.width.value().clamp(0.0, span);
    let at = transport.at.value().clamp(0.0, width);
    let p = at + h * v;
    let (advance, at, width) = if p > width {
        let grown = p.min(span);
        (p - width, grown, grown)
    } else if p < 0.0 {
        (-p, 0.0, (width - p).min(span))
    } else {
        (0.0, p, width)
    };
    let t = width / span;
    let w = t * t * (3.0 - 2.0 * t);
    (MetersPerSecond::new(advance / h * w), Transport { at: Meters::new(at), width: Meters::new(width) })
}
