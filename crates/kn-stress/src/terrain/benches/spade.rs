//! A hand shovel as a body: a steel blade on an ash shaft with a grip across its end (`docs/catalogue/tools.md`, `shovel`).

use kn_couple_terrain::{Shovel, ShovelBlade};
use kn_math::DVec3;
use kn_physics::{Assembly, BodyDesc, BodyId, Material, Part, Pose, Shape, World};
use kn_terrain_soil::SoilKind;
use kn_units::{KilogramsPerCubicMeter, Meters};

use crate::seen::{Moving, Piece};

/// The blade: 0.2 m wide and 0.28 m long, of 3 mm steel ground to 2 mm at its edge; the shaft, ash, 34 mm thick.
pub(super) const BLADE: ShovelBlade =
    ShovelBlade { length: Meters::new(0.28), dish: Meters::new(0.03), edge: Meters::new(0.002) };
pub(super) const WIDE: f64 = 0.2;
/// How thick its body has it, m, and the density that makes it weigh what 3 mm of steel does: the solver's shapes are no thinner.
const PLATE: f64 = 0.006;
const LIGHT: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(7_850.0 * 0.003 / PLATE);
const SHAFT: f64 = 0.034;
/// Ash, dry (*Wood Handbook*, Forest Products Laboratory, 2010, table 5-3: 0.60).
const ASH: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(600.0);
/// The body's origin, m from the edge.
pub(super) const ORIGIN: f64 = 0.5;
/// How high over its middle the heap on an empty blade is drawn, m: under its face, where nobody sees it.
const HIDDEN: f64 = 0.001;
/// How far over the face it is once it is seen, m.
const CLEAR: f64 = 0.0015;

/// A shovel whose grip is `grip` m from its edge, numbered `id` in the terrain's commits, its origin at `pose`: +x to the edge, +y out of the blade's face.
pub(super) fn made(world: &mut World, grip: f64, id: u32, pose: Pose) -> Option<(BodyId, Shovel)> {
    let ash = Material { density: ASH, youngs_modulus: Material::WOOD.youngs_modulus, ..Material::STEEL };
    let steel = Material { density: LIGHT, ..Material::STEEL };
    let length = grip - 0.5 * BLADE.length.value();
    let plate = Part::new(
        Shape::cuboid(DVec3::new(BLADE.length.value(), PLATE, WIDE)),
        DVec3::X * (ORIGIN - 0.5 * BLADE.length.value()),
    );
    let shaft =
        Part::new(Shape::cuboid(DVec3::new(length, SHAFT, SHAFT)), DVec3::new(ORIGIN - grip + 0.5 * length, 0.02, 0.0));
    let across = Part::new(Shape::cuboid(DVec3::new(SHAFT, SHAFT, 0.12)), DVec3::new(ORIGIN - grip, 0.02, 0.0));
    let made = Assembly::of(&[(plate, steel), (shaft, ash), (across, ash)])?;
    let like = Shape::cuboid(DVec3::new(grip, SHAFT, WIDE));
    let body = world.add_body(&BodyDesc::dynamic(like, ash, pose)).ok()?;
    if !world.reshape(body, &made) {
        return None;
    }
    let ends = [-0.5, 0.5].map(|z| DVec3::new(ORIGIN, 0.0, z * WIDE));
    Some((body, Shovel::new(world, (body, id), ends, BLADE).ok()?))
}

/// Draws the soil on the blade of `shovel`, whose body is `body`: a heap over most of its face, as thick as what is on it. Empty, the heap lies inside the plate.
pub(super) fn laden(world: &World, (body, shovel): (BodyId, &Shovel), out: &mut Moving) {
    let Some(pose) = world.pose(body) else { return };
    let soil = shovel.load().soil();
    let kind = SoilKind::Loam;
    let (long, wide) = (0.85 * BLADE.length.value(), 0.88 * WIDE);
    let size = DVec3::new(long, high(soil.mass().value() / kind.params().bank_density.value() / (long * wide)), wide);
    let at = DVec3::new(ORIGIN - 0.5 * BLADE.length.value(), 0.5 * size.y, 0.0);
    out.pieces.push((Piece::Soil(kind), size, pose.compose(&Pose::at(at))));
}

/// How high over the blade's middle a heap `deep` m deep is drawn, m: under the blade's face until it stands clear of it, so that the two never lie in one plane.
fn high(deep: f64) -> f64 {
    let top = HIDDEN + deep;
    if top < 0.5 * PLATE + CLEAR { HIDDEN } else { top }
}

#[cfg(test)]
mod tests {
    use super::{PLATE, high};

    /// The flicker check found the heap in the blade's own face as the first soil came on (§1283).
    #[test]
    fn a_heap_never_lies_in_the_blades_face() {
        let tops = (0..1000).map(|k| high(f64::from(k) * 2e-5));
        assert!(tops.clone().all(|top| (top - 0.5 * PLATE).abs() > 1e-3), "{:?}", tops.collect::<Vec<_>>());
        assert!(high(0.05) > 0.05);
    }
}
