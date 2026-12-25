//! The soil's bearing capacity under a contact that knows how deep it stands: from the firm ground beside it
//! (`docs/decisions.md` §490). Shared by every contact that measures its own depth: rigid wheels, shoes and pads
//! (`kn-couple-terrain`).

use kn_math::DVec3;
use kn_terrain_contact::{PatchQuery, PatchSample};
use kn_terrain_soil::{Footing, Founded};
use kn_terrain_world::{CELL, CellPos, World};
use kn_units::{Meters, Pascals};

use super::sample::{level, units_m};

/// The height of the firm ground beside the patch `q`: on each side the mean of the bank at four points along its
/// length, half a cell out from its edge, and of the two sides the lower, as the soil fails out on its weaker side.
///
/// The bank, not the loose soil on it: Terzaghi's surcharge `q = γ D` is the soil from the footing's base up to the
/// ground around it, over the whole width its failure wedges reach (Terzaghi, *Theoretical Soil Mechanics*, 1943; Das,
/// *Principles of Foundation Engineering*, 7th ed., 2010, §3.3), a few footing widths. The berm a rut pushes up is a
/// ridge a cell or two wide on that ground, and it moves: each time the loose soil slides to rest it runs back into the
/// rut it came from.
#[must_use]
pub fn firm_beside(world: &World, q: &PatchQuery) -> Meters {
    let centre = DVec3::from_array(q.centre.map(Meters::value));
    let (forward, right) = (level(q.forward), level(q.right));
    let out = 0.5 * (q.width.value() + CELL.value());
    let mut walk = world.walk();
    let mut side = |out: f64| {
        let along = [-0.375, -0.125, 0.125, 0.375].map(|f| {
            let p = centre + forward * (f * q.length.value()) + right * out;
            units_m(walk.solid_units(CellPos::under(Meters::new(p.x), Meters::new(p.z))))
        });
        along.iter().sum::<f64>() / 4.0
    };
    Meters::new(side(-out).min(side(out)))
}

/// A contact `width` by `length` on the soil `found` under it, for [`carries`] to ask at any depth.
#[must_use]
pub fn founded(found: &PatchSample, [width, length]: [Meters; 2]) -> Founded {
    let b = &found.bearing;
    Founded::new(&Footing::new(width, length), b.cohesion, b.friction, b.unit_weight)
}

/// What the soil under a contact `on` it ([`founded`]) carries, its base `depth` under the firm ground beside it
/// ([`firm_beside`]): `q_u(D) = c N_c s_c + γ D N_q s_q + ½ γ B N_γ s_γ` (Terzaghi 1943; Vesić 1973; Das 2010, ch. 3),
/// `D` none where that ground lies lower than the base, and no more than the footing's width, the range of Terzaghi's
/// shallow footing (Das 2010, §3.2).
#[must_use]
pub fn carries(on: &Founded, depth: Meters) -> Pascals {
    on.capacity(Meters::new(depth.value().clamp(0.0, on.width().value().max(0.0))))
}
