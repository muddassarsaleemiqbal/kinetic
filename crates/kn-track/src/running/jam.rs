//! What stones and packed mud between a chain and its wheels take of the chain's slack (`tracks.md` §3.2).

use kn_units::Meters;

/// How much longer a chain's way round a wheel of `radius` is with a stone `stone` thick between them: the two tangents
/// from the stone's top to the wheel less the arc they leave, `2 (√((r + d)² − r²) − r cos⁻¹(r / (r + d)))`.
#[must_use]
pub fn bridged(stone: Meters, radius: Meters) -> Meters {
    let (d, r) = (stone.value().max(0.0), radius.value());
    if r <= 0.0 {
        return Meters::new(0.0);
    }
    let out = r + d;
    Meters::new(2.0 * (libm::sqrt(out * out - r * r) - r * libm::acos(r / out)))
}

/// How much longer the way is round a wheel the chain wraps by half a turn with mud packed `thick` on it.
#[must_use]
pub fn caked(thick: Meters) -> Meters {
    Meters::new(core::f64::consts::PI * thick.value().max(0.0))
}
