//! Loose bodies: boxes, spheres, a stack, a hanging chain, a thousand and ten thousand boxes, and a thrown ball.

use kn_math::DVec3;
use kn_physics::{BodyDesc, JointDesc, JointFriction, JointKind, Material, Pose, Shape};
use kn_units::{Meters, NewtonMeters};

use crate::look::Look;
use crate::sim::Lab;

/// A grid index as a coordinate.
fn f(i: u32) -> f64 {
    f64::from(i)
}

/// Twenty-seven half-metre wooden crates dropped in a loose cube from two metres up.
pub(super) fn boxes(lab: &mut Lab, at: DVec3) {
    for (i, j, k) in (0..27).map(|n| (n % 3, n / 3 % 3, n / 9)) {
        let jitter = DVec3::new(0.03 * f(k), 0.0, -0.02 * f(i));
        let p = at + DVec3::new(0.6 * f(i) - 0.6, 2.0 + 0.6 * f(k), 0.6 * f(j) - 0.6) + jitter;
        lab.add(BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.5)), Material::WOOD, Pose::at(p)), Look::Plain);
    }
}

/// Ten balls of steel, rubber and wood dropped together.
pub(super) fn spheres(lab: &mut Lab, at: DVec3) {
    let materials = [Material::STEEL, Material::RUBBER, Material::WOOD];
    for n in 0..10_u32 {
        let material = materials.get(usize::try_from(n % 3).unwrap_or(0)).copied().unwrap_or(Material::WOOD);
        let radius = Meters::new(0.15 + 0.05 * f(n % 4));
        let p = at + DVec3::new(0.5 * f(n % 5) - 1.0, 2.0 + 0.7 * f(n / 5), 0.3 * f(n % 3));
        lab.add(BodyDesc::dynamic(Shape::Sphere { radius }, material, Pose::at(p)), Look::Plain);
    }
}

/// Ten crates stacked into a tower.
pub(super) fn stack(lab: &mut Lab, at: DVec3) {
    for k in 0..10 {
        let p = at + DVec3::new(0.0, 0.25 + 0.5 * f(k), 0.0);
        lab.add(BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.5)), Material::WOOD, Pose::at(p)), Look::Plain);
    }
}

/// Fifty 0.2 m steel links on ball joints, hanging from a beam eleven metres up and laid out sideways, so they
/// fall and swing. Each joint has a little dry friction, as steel links rubbing do.
pub(super) fn chain(lab: &mut Lab, at: DVec3) {
    let top = at + DVec3::new(-5.0, 11.0, 0.0);
    let Some(anchor) =
        lab.add(BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(top)), Look::Plain)
    else {
        return;
    };
    let link = Shape::Capsule { half_length: Meters::new(0.07), radius: Meters::new(0.025) };
    let mut prev = (anchor, DVec3::new(0.1, 0.0, 0.0));
    for i in 0..50 {
        let centre = top + DVec3::new(0.2 + 0.2 * f(i), 0.0, 0.0);
        let Some(body) = lab.add(BodyDesc::dynamic(link, Material::STEEL, Pose::at(centre)), Look::Plain) else {
            return;
        };
        let joint = JointDesc::new(JointKind::Ball, prev.1, DVec3::new(-0.1, 0.0, 0.0), DVec3::X)
            .with_friction(JointFriction { torque: NewtonMeters::new(0.05), ..JointFriction::default() });
        if lab.world.add_joint(prev.0, body, &joint).is_err() {
            return;
        }
        prev = (body, DVec3::new(0.1, 0.0, 0.0));
    }
}

/// A thousand 0.4 m crates in a 10 × 10 × 10 block, dropped from just above the ground.
pub(super) fn thousand(lab: &mut Lab, at: DVec3) {
    for n in 0..1000_u32 {
        let (i, j, k) = (n % 10, n / 10 % 10, n / 100);
        let p = at + DVec3::new(0.45 * f(i) - 2.0, 0.3 + 0.45 * f(k), 0.45 * f(j) - 2.0);
        lab.add(BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.4)), Material::WOOD, Pose::at(p)), Look::Plain);
    }
}

/// Ten thousand 0.4 m crates in four layers of 50 × 50, a little apart, dropped from just above the ground: the
/// solver's 10,000-body scene (Phase 1), as the solver's benchmark has it (`kn-physics/examples/bench.rs`).
pub(super) fn ten_thousand(lab: &mut Lab, at: DVec3) {
    for n in 0..10_000_u32 {
        let (i, j, k) = (n % 50, n / 50 % 50, n / 2_500);
        let p = at + DVec3::new(0.44 * f(i) - 11.0, 0.21 + 0.42 * f(k), 0.44 * f(j) - 11.0);
        lab.add(BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.4)), Material::WOOD, Pose::at(p)), Look::Plain);
    }
}

/// A 0.15 m steel ball (110 kg) thrown at 20 m/s.
pub(crate) fn throw(lab: &mut Lab, from: DVec3, direction: DVec3) {
    let mut ball = BodyDesc::dynamic(Shape::Sphere { radius: Meters::new(0.15) }, Material::STEEL, Pose::at(from));
    ball.velocity = direction.normalize_or(DVec3::NEG_Z) * 20.0;
    lab.add(ball, Look::Plain);
}
