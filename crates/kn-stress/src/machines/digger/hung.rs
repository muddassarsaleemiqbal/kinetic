//! What hangs in the bucket's place on the digger's arm: where it is held, and its steel.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, MassProperties, Material, Pose, Shape, World};
use kn_units::{KilogramMetersSquared, Kilograms};

use super::build::bucket_pin;
use super::geometry::TEETH;

/// The frame of a tool where a bucket's pose would be `at`: its `x` from the arm's pin to where a bucket has its teeth, so that the operator who brings
/// those over a place holds the tool plumb over it.
pub(super) fn hung(at: Pose) -> Pose {
    let along = DQuat::from_rotation_z(libm::atan2(TEETH[1], -TEETH[0]));
    Pose::new(at.transform_point(bucket_pin()), at.rotation * along)
}

/// Where a bucket's teeth would be with the tool plumb and the point `long` m down it at `point`.
pub(super) fn teeth(point: DVec3, long: f64) -> DVec3 {
    point + DVec3::Y * (long - libm::hypot(TEETH[0], TEETH[1]))
}

/// A steel box of `size` weighing `mass` at `pose` in collision group `id`.
pub(super) fn block(world: &mut World, size: DVec3, mass: f64, pose: Pose, id: u32) -> Option<BodyId> {
    let shape = Shape::cuboid(size);
    let i = |a: f64, b: f64| KilogramMetersSquared::new(mass * (a * a + b * b) / 12.0);
    let inertia = [i(size.y, size.z), i(size.x, size.z), i(size.x, size.y)];
    let props = MassProperties { mass: Kilograms::new(mass), inertia, volume: shape.volume() };
    let body = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props)).ok()?;
    world.set_group(body, id);
    Some(body)
}
