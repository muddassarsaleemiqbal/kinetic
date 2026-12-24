//! The soil a digging tool has over its lip (`docs/decisions.md` §1268): its kind as the weather has left it, and as hard as it stands packed.

use kn_terrain_soil::{SoilKind, SoilParams, wet_strength};
use kn_terrain_world::{CellPos, World};
use kn_units::{Meters, Pascals, Radians};

/// `kind`'s soil at `cell` as a tool `depth` deep in it meets it: its weight and strength by its water, its frost, and what it is packed to over
/// that depth ([`World::packed`]).
#[must_use]
pub fn dug(world: &World, cell: CellPos, kind: SoilKind, depth: Meters) -> SoilParams {
    let soil = world.condition(cell).soil(kind, depth);
    let packed = if world.fill(cell).is_empty() { None } else { world.packed(cell, kind, depth) };
    match packed {
        Some(p) => SoilParams { bank_density: p.density, ..holds(world, cell, (kind, soil), (p.cohesion, p.friction)) },
        None => soil,
    }
}

/// `soil`, `kind` as the weather has left it at `cell`, packed until it holds together with `cohesion` and `friction` at its own kind's water. Water takes the same share of
/// what packing gave as of the bank's own.
pub(super) fn holds(
    world: &World,
    cell: CellPos,
    (kind, soil): (SoilKind, SoilParams),
    (cohesion, friction): (Pascals, Radians),
) -> SoilParams {
    let own = kind.params();
    if (cohesion, friction) == (own.cohesion, own.friction) {
        return soil;
    }
    let tan = |a: Radians| libm::tan(a.value());
    let wet = wet_strength(kind, f64::from(world.moisture(cell)) / 255.0).0.value() / own.cohesion.value().max(1.0);
    SoilParams {
        cohesion: Pascals::new(soil.cohesion.value() + (cohesion.value() - own.cohesion.value()) * wet.min(1.0)),
        friction: Radians::new(libm::atan(tan(soil.friction) * tan(friction) / tan(own.friction))),
        ..soil
    }
}
