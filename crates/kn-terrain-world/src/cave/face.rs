//! The height a face holds over a given run.

use kn_terrain_soil::culmann_height;
use kn_units::{Meters, Pascals, PascalsPerMeter, Radians};

/// Standard gravity, 9.806 65 m/s² (3rd CGPM, 1901; ISO 80000-3), for a soil's unit weight `γ = ρ g`.
pub const GRAVITY: f64 = 9.806_65;

/// Whether a face `high` over a horizontal `run` stands, in soil of cohesion `c`, friction of slope `rubs` and unit weight `γ`: whether
/// [`stable_height`] over that run is no less, without finding it. It is Culmann's height with its sines and cosines had from the slopes'
/// roots; within a thousandth of falling, the height itself says.
#[must_use]
pub(super) fn stands((cohesion, rubs): (f64, f64), unit_weight: f64, [high, run]: [f64; 2]) -> bool {
    if high <= run * rubs * 0.999 {
        return true;
    }
    let (face, soil) = (1.0 / libm::sqrt(high * high + run * run), 1.0 / libm::sqrt(1.0 + rubs * rubs));
    let (sin, cos) = (high * face, run * face);
    let below = 1.0 - (cos * soil + sin * rubs * soil);
    // Near its friction's own slope the difference has no digits left.
    if below < 1e-6 || high * unit_weight * below > 0.999 * 4.0 * cohesion * sin * soil {
        let (c, phi) = (Pascals::new(cohesion), Radians::new(libm::atan(rubs)));
        let slope = Radians::new(libm::atan2(high, run));
        return culmann_height(c, phi, PascalsPerMeter::new(unit_weight), slope).is_none_or(|hc| high <= hc.value());
    }
    true
}

/// The highest crest a face keeps over a horizontal `run` from its toe, in soil of cohesion `c`, friction angle `φ`
/// and unit weight `γ`.
///
/// A crest `H` above a toe `run` away is a planar face at `β = atan(H / run)`, which Culmann's wedge holds up to
/// `H_c(β)` (`kn_terrain_soil::culmann_height`). `H_c` falls as `β` rises and `β` rises with `H`, so there is one
/// largest `H` with `H ≤ H_c(atan(H / run))`: at least `run · tan φ` (a face no steeper than `φ` stands at any
/// height), with an upper end found by doubling, and the two closed in by sixty halvings, the same on every machine. For a soil with no cohesion it is exactly `run · tan φ`.
#[must_use]
pub fn stable_height(cohesion: Pascals, friction: Radians, unit_weight: PascalsPerMeter, run: Meters) -> Meters {
    let (r, phi) = (run.value().max(0.0), friction.value());
    let low = r * libm::tan(phi);
    let holds = |h: f64| {
        let beta = Radians::new(libm::atan2(h, r));
        culmann_height(cohesion, friction, unit_weight, beta).is_none_or(|hc| h <= hc.value())
    };
    let vertical = culmann_height(cohesion, friction, unit_weight, Radians::new(core::f64::consts::FRAC_PI_2))
        .map_or(0.0, |m| m.value());
    let mut lo = low;
    if !holds(lo) {
        return Meters::new(lo);
    }
    // An upper end that fails, found by doubling: H_c(β) ≥ the vertical face's height for every β, and a crest can
    // stand a little past it over a short run, so the vertical height itself is not an upper end.
    let mut hi = 2.0 * low.max(vertical).max(r);
    for _ in 0..64 {
        if !holds(hi) {
            break;
        }
        lo = hi;
        hi *= 2.0;
    }
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if holds(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    Meters::new(lo)
}
