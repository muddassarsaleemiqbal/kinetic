//! What the soil under a tyre carries (Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.5.2; Bekker 1969).

use kn_terrain_contact::PatchSample;
use kn_tyre::patch::half_length;
use kn_tyre::size::Generated;
use kn_tyre::soft::SoftTyre;
use kn_units::{Meters, Pascals};

/// The tyre of `size` at gauge pressure `pressure` on soft ground: its ground pressure `p_g = p_gauge + p_carcass`,
/// `p_carcass = K_c δ_nom / A_nom` (Wong 2008, §2.5.2), with the carcass's own stiffness `K_c` of its vertical spring,
/// `δ_nom` the deflection at its rated load and placard pressure and `A_nom` its patch there, `2 a b`
/// (`kn_tyre::patch`).
pub(super) fn soft(size: &Generated, pressure: Pascals) -> SoftTyre {
    let nominal = size.spring.deflection(size.rated, size.placard);
    let half = half_length(size.free, nominal, size.construction);
    let area = 2.0 * half.value() * size.tread.value();
    SoftTyre::of(size.free, size.tread, pressure, (size.spring.carcass, nominal, area))
}

/// The load the soil `found` carries under `tyre` standing `z` deep under the virgin ground, newtons, or infinity where
/// it carries whatever the tyre puts on it.
///
/// While the soil's pressure at `z` under the tyre's width, `p(z)`, is less than the tyre's ground pressure `p_g`, the
/// tyre presses it as Bekker's rigid wheel of its free radius `r₀`, `W = b √(2 r₀ z) (3 − n) p(z) / 3` (Wong 2008,
/// eq. 2.54, the rigid mode of §2.5.2; the rigid wheel of `kn-couple-terrain`), its mean pressure no more than the
/// soil's bearing capacity `q_u` (Terzaghi; Wong 2008, §2.4), as the rigid wheel's is. Where the soil carries `p_g`
/// (`p(z)` and `q_u` both reach it) the tyre is the softer and flattens on it at `p_g`, at the sinkage `z(p_g)` of the
/// elastic mode, whatever its load.
///
/// `q_u` is the capacity at the depth the tread stands in its own rut, the ground beside it a surcharge its failure
/// wedges must lift (`γ D N_q s_q`, Terzaghi 1943; Das, *Principles of Foundation Engineering*, 7th ed., 2010, ch. 3), as
/// a track's station's is (`docs/decisions.md` §372). Read at the surface, a light truck's 0.265 m tread on dense gravel
/// carried 68 kPa however deep it went, and sank through the gravel (C1, §484).
pub(super) fn carried(found: &PatchSample, tyre: &SoftTyre, z: f64) -> f64 {
    let law = &found.bekker.law;
    let (r, b, z) = (tyre.free.value(), tyre.tread, z.max(0.0));
    let p = law.pressure(b, Meters::new(z)).value();
    let most = found.bearing.embedded.value();
    if p.min(most) >= tyre.ground.value() {
        return f64::INFINITY;
    }
    let chord = libm::sqrt(2.0 * r * z);
    (b.value() * chord * ((3.0 - law.n) / 3.0 * p).min(most)).max(0.0)
}
