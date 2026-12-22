//! What the soil under a tyre carries (Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.5.2; Bekker 1969).

use kn_terrain::Crossed;
use kn_terrain_world::UNIT;
use kn_tyre::patch::half_length;
use kn_tyre::size::Generated;
use kn_tyre::soft::SoftTyre;
use kn_units::{Meters, Pascals};

/// How far short of the depth it was pressed to the ground may read: its rut's floor is a whole 40 µm unit, rounded up
/// (`kn_terrain::rut_floor`), and the memory its virgin datum is read back from is rounded too.
const ROUNDED: Meters = Meters::new(2.0 * UNIT.value());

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

/// The load the soil carries under `tyre` standing on a floor `z` deep under the virgin ground, newtons, or infinity
/// where it carries whatever the tyre puts on it: `layers` the bank's layers from the datum down to the floor
/// ([`kn_terrain::crossed`]) and `most` the soil's bearing capacity `q_u` there.
///
/// While the pressure of the soil its floor lies in, `p(z)` from that layer's own top under the tyre's width, is less
/// than the tyre's ground pressure `p_g`, the tyre presses it as Bekker's rigid wheel of its free radius `r₀`, `W = b
/// √(2 r₀ z) (3 − n) p(z) / 3` (Wong 2008, eq. 2.54, the rigid mode of §2.5.2; the rigid wheel of
/// `kn-couple-terrain`), its mean pressure no more than `q_u` (Terzaghi; Wong 2008, §2.4), as the rigid wheel's is.
/// Where the soil carries `p_g` (`p(z)` and `q_u` both reach it) the tyre is the softer and flattens on it at `p_g`, at
/// the sinkage `z(p_g)` of the elastic mode, whatever its load.
///
/// In layered ground the rim's arc meets each layer over its own span: a layer pressed through bears on the arc
/// between the depths where it starts and ends, `√(2 r₀ (z − z_top)) − √(2 r₀ (z − z_end))` long, at the mean its whole
/// thickness gives, `(3 − n) p / 3`. In one layer that is Bekker's wheel (`docs/decisions.md` §518).
///
/// `q_u` is the capacity at the depth the tread stands in its own rut, the ground beside it a surcharge its failure
/// wedges must lift (`γ D N_q s_q`, Terzaghi 1943; Das, *Principles of Foundation Engineering*, 7th ed., 2010, ch. 3), as
/// a track's station's is (`docs/decisions.md` §372). Read at the surface, a light truck's 0.265 m tread on dense gravel
/// carried 68 kPa however deep it went, and sank through the gravel (C1, §484).
pub(super) fn carried(layers: impl Iterator<Item = Crossed>, tyre: &SoftTyre, most: Pascals) -> f64 {
    let (r, b, most) = (tyre.free.value(), tyre.tread, most.value());
    let layers: Vec<Crossed> = layers.collect();
    let Some(bank) = layers.last() else { return 0.0 };
    let pressure = |c: &Crossed| c.pressure(b).value();
    // A sinkage worked out from a pressure gives it back but for the arithmetic's last places.
    if pressure(bank).min(most) >= tyre.ground.value() * (1.0 - 1e-9) {
        return f64::INFINITY;
    }
    // The rim meets the soil along the ground, its depth square to it.
    let arc = |depth: f64| libm::sqrt(2.0 * r * (bank.bottom - depth).max(0.0) * bank.lean);
    let load = |c: &Crossed| (arc(c.top) - arc(c.bottom)) * ((3.0 - c.law.n) / 3.0 * pressure(c)).min(most);
    (b.value() * layers.iter().map(load).sum::<f64>()).max(0.0)
}

/// The depth `tyre` stands at in a rut that reads `depth` deep, m: where that is no more than the ground's rounding
/// ([`ROUNDED`]) short of the depth at which the soil carries the tyre's ground pressure, that depth, and else the rut's own.
///
/// Held to what it read, a tractor's tyre in its own finished rut stood a few micrometres short on some steps, took itself
/// for a rigid wheel there and dug 1.5 cm deeper. Let off the rounding alone, it left each new cell a rounding shallower than the
/// last until it was past it, and then dug the same way (`docs/decisions.md` §661).
pub(super) fn finished(layers: impl Iterator<Item = Crossed>, tyre: &SoftTyre, most: Pascals, depth: f64) -> f64 {
    let Some(bank) = layers.last() else { return depth };
    let carries = bank.top + bank.sinkage(tyre.tread, tyre.ground).value();
    let short = carries - depth;
    if most >= tyre.ground && short > 0.0 && short <= ROUNDED.value() { carries } else { depth }
}
