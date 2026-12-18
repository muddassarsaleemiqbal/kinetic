//! Two 20 t vehicles 12 m apart, centre to centre, free in space at no gravity.

use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, MassProperties, Material, Pose, Settings, Shape, World};
use kn_units::{KilogramMetersSquared, Kilograms, Seconds};

/// Each vehicle's mass.
pub(super) const MASS: f64 = 20_000.0;
/// Their centres' distance at rest.
pub(super) const APART: f64 = 12.0;

pub(super) fn vehicle(w: &mut World, x: f64, v: f64) -> BodyId {
    let shape = Shape::cuboid(DVec3::new(10.0, 2.0, 2.8));
    let i = MASS * 10.0;
    let props = MassProperties {
        mass: Kilograms::new(MASS),
        inertia: [i, i, i].map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let mut desc =
        BodyDesc::dynamic(shape, Material::STEEL, Pose { position: DVec3::new(x, 0.0, 0.0), ..Pose::default() })
            .with_mass(props);
    desc.velocity = DVec3::X * v;
    let id = w.add_body(&desc).unwrap();
    w.set_group(id, 1);
    id
}

/// A world stepped at `step`, and the first vehicle moving at `v` toward the second at rest.
pub(crate) fn pair(v: f64, step: f64) -> (World, [BodyId; 2]) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, step: Seconds::new(step), ..Settings::default() });
    let a = vehicle(&mut w, 0.0, v);
    let b = vehicle(&mut w, APART, 0.0);
    (w, [a, b])
}

/// Their separation past rest.
pub(super) fn separation(w: &World, [a, b]: [BodyId; 2]) -> f64 {
    w.pose(b).unwrap().position.x - w.pose(a).unwrap().position.x - APART
}

/// The rate they close at.
pub(super) fn closing(w: &World, [a, b]: [BodyId; 2]) -> f64 {
    w.velocity(a).unwrap().0.x - w.velocity(b).unwrap().0.x
}
