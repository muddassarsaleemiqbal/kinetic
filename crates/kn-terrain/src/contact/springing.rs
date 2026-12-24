//! The compaction resistance of soil that springs back (issue #134; `docs/decisions.md` §529).
//!
//! A flat contact on soil with an elastic modulus presses it along its elastic line `p = δ / c` until that line meets
//! Bekker's virgin curve `p(z)`, then down the curve; let go, the soil comes back `δ = c p` and leaves a rut `z − δ`
//! (Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.4.3, fig. 2.33: repetitive loading). Pressed again it climbs
//! the same line to the pressure it carried, and only then yields. So a rut `r` was left from the depth `z` with
//! `z − c p(z) = r`, and pressing ground of rut `s` on to a rut `r` costs, an area,
//!
//! `[W(z_r) − ½ c p(z_r)²] − [W(z_s) − ½ c p(z_s)²]`, `W(z) = ∫₀ᶻ p dz`:
//!
//! the work down the curve less what the soil gives back. The memory stays the rut's; its loaded depth is found from it.

use kn_terrain_world::{CellPos, World};
use kn_units::{Meters, Newtons, Pascals};

use super::law::Column;
use super::memory::{Ahead, work_between};

/// How soil under a contact gives before it yields: what the contact's pressure presses it in elastically, m/Pa, and
/// the most pressure it carries, its bearing capacity.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Springing {
    /// The elastic press an area's pressure makes, m/Pa: the contact's area over its elastic stiffness.
    pub give: f64,
    /// The soil's bearing capacity.
    pub most: Pascals,
}

/// The compaction resistance [`super::compaction_ahead`] gives of the ground ahead, on soil that springs back: `low`
/// the floor of the rut the contact leaves over each point's cell, once the soil has come back behind it. A contact in its leader's rut
/// that leaves it no deeper pays nothing, however deep the soil gives under it.
#[must_use]
pub fn compaction_springing(
    world: &World,
    ahead: &[Ahead; 4],
    (width, low): (Meters, impl Fn(CellPos, Meters) -> Meters),
    soil: Springing,
) -> Newtons {
    let sum: f64 = ahead
        .iter()
        .map(|&Ahead { cell, datum, yielded }| {
            let floor = low(cell, datum).value();
            let datum = datum.value();
            let (rut, was) = (datum - floor, yielded.value());
            if rut <= was {
                return 0.0;
            }
            // Each root is looked for forty times over, in the same ground.
            let bank = Column::of(world, cell);
            let curve = |z: f64| bank.virgin_pressure((datum, datum - z), width).value().min(soil.most.value());
            // The soil gives square to the ground, so further straight down.
            let down = Springing { give: soil.give / bank.lean(), ..soil };
            let (new, old) = (loaded(curve, rut, down), loaded(curve, was, down));
            let back = |z: f64| 0.5 * soil.give * curve(z) * curve(z);
            let pressed: f64 = bank.crossed(datum, datum - new).map(|c| work_between(&c, width, old)).sum();
            (pressed - (back(new) - back(old))).max(0.0)
        })
        .sum();
    Newtons::new(width.value() * sum / 4.0)
}

/// The depth a rut `rut` deep was pressed to before the soil came back: the root of `z − c p(z) = rut` where the
/// elastic line last meets the curve `p`, by bisection from the deepest it can be to the rut itself.
fn loaded(curve: impl Fn(f64) -> f64, rut: f64, soil: Springing) -> f64 {
    let (mut low, mut high) = (rut, rut + soil.give * soil.most.value());
    // To a 40 µm unit's thousandth from any depth of soil: 2⁻⁴⁰ of a metre.
    for _ in 0..40 {
        let z = 0.5 * (low + high);
        if z - soil.give * curve(z) > rut {
            high = z;
        } else {
            low = z;
        }
    }
    0.5 * (low + high)
}
