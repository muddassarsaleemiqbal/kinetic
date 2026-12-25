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

use kn_math::{halved, halved_by, halved_near};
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
            // Each root is looked for many times over, in the same ground.
            let bank = Column::of(world, cell);
            let curve = |z: f64| bank.virgin_pressure((datum, datum - z), width).value().min(soil.most.value());
            // The soil gives square to the ground, so further straight down.
            let down = Springing { give: soil.give / bank.lean(), ..soil };
            let power = |rut: f64| bank.power(datum, datum - rut - down.give * down.most.value());
            let (new, old) = (loaded(curve, rut, down, power(rut)), loaded(curve, was, down, power(was)));
            let back = |z: f64| 0.5 * soil.give * curve(z) * curve(z);
            let pressed: f64 = bank.crossed(datum, datum - new).map(|c| work_between(&c, width, old)).sum();
            (pressed - (back(new) - back(old))).max(0.0)
        })
        .sum();
    Newtons::new(width.value() * sum / 4.0)
}

/// The depth a rut `rut` deep was pressed to before the soil came back: the root of `z − c p(z) = rut` where the
/// elastic line last meets the curve `p`, by bisection from the deepest it can be to the rut itself.
///
/// Where one layer alone is met, whose pressure rises as the depth to a `power` of 1 or less, what is left over falls to nought once and then rises, so the middles
/// near its root are all that need a look ([`halved_near`]), and the bits are the same.
fn loaded(curve: impl Fn(f64) -> f64, rut: f64, soil: Springing, power: Option<f64>) -> f64 {
    let deepest = rut + soil.give * soil.most.value();
    let over = |z: f64| z - soil.give * curve(z) - rut;
    let up = |over: f64| !matches!(over.partial_cmp(&0.0), Some(core::cmp::Ordering::Greater));
    // To a 40 µm unit's thousandth from any depth of soil: 2⁻⁴⁰ of a metre.
    let (ends, steps) = ([rut, deepest], 40);
    let all = || halved(ends, steps, |z| up(over(z)));
    let near = |place: f64| halved_near(ends, steps, (place, NEAR), |z| up(over(z))).unwrap_or_else(all);
    let [low, high] = match power {
        None => all(),
        // The soil gave all it carries: pressed as deep as it can be.
        Some(_) if over(deepest) <= NEAR => near(deepest),
        Some(_) if rut > 0.0 => halved_by(ends, steps, NEAR, (over, up)),
        // On ground not pressed yet `z = c k zⁿ` has its root in closed form.
        Some(n) => {
            let z = deepest / 1_024.0;
            let place = libm::pow(soil.give * curve(z) / libm::pow(z, n), 1.0 / (1.0 - n));
            if n < 1.0 && place.is_finite() { near(place) } else { near(0.0) }
        }
    };
    0.5 * (low + high)
}

/// How near its root rounding leaves the sign of what [`loaded`] looks at in doubt, m.
const NEAR: f64 = 2e-14;

#[cfg(test)]
mod tests;
