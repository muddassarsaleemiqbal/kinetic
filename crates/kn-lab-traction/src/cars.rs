//! Bench 2's ground, drawn once when it is built: the asphalt at its slope, marks along it and across it that show its
//! speed, the lane change's cones and the skidpad's circle.

use bevy::prelude::*;
use kn_shell::draw::f32_of;
use kn_shell::{Placed, Wardrobe};
use kn_stress::traction::bench::car::Cars;

use crate::look::{Laid, matt};
use crate::sim::{Lab, Rig};

/// The asphalt's side, m.
const ROAD: f32 = 4e3;
/// Between two marks along the road and round the circle, m; how many along it, and a mark's length and width.
const EVERY: f64 = 6.0;
const MARKS: u32 = 120;
const MARK: Vec3 = Vec3::new(2.0, 0.01, 0.12);
/// A cone's height and foot, m (ISO 3888-2: at least 500 mm high).
const CONE: (f32, f32) = (0.5, 0.14);

/// Where the marks lie and how each is turned about the vertical, and where the cones stand, `(x, z)`.
pub(crate) fn layout(cars: &Cars) -> (Vec<(Vec3, f32)>, Vec<Vec3>) {
    let marks = if let Some(radius) = cars.circle() {
        let n = libm::floor(core::f64::consts::TAU * radius / EVERY);
        (0u32..)
            .map(f64::from)
            .take_while(|k| *k < n)
            .map(|k| {
                let a = core::f64::consts::TAU * k / n;
                let at = Vec3::new(f32_of(radius * libm::sin(a)), 0.0, f32_of(radius * (libm::cos(a) - 1.0)));
                (at, f32_of(a))
            })
            .collect()
    } else {
        // Beside the vehicle's own line, on its right.
        (0..MARKS).map(|k| (Vec3::new(f32_of(EVERY * f64::from(k)), 0.0, 6.0), 0.0)).collect()
    };
    let cones = cars.cones_at().map_or_else(Vec::new, |(lanes, along)| {
        lanes.iter().flat_map(|l| l.cones()).map(|[x, z]| Vec3::new(f32_of(x + along), 0.0, f32_of(z))).collect()
    });
    (marks, cones)
}

/// Draws the ground of a bench just built.
pub(crate) fn draw(mut commands: Commands, lab: Res<Lab>, mut wardrobe: Wardrobe) {
    let Rig::Cars(cars) = &lab.rig else { return };
    let tilt = Quat::from_rotation_z(f32_of(cars.slope()));
    let road = wardrobe.paint(matt([96, 96, 100]));
    commands.spawn((
        Laid,
        Mesh3d(wardrobe.meshes.add(Cuboid::new(ROAD, 0.02, ROAD))),
        MeshMaterial3d(road),
        Placed::from(Transform::from_translation(tilt * Vec3::new(0.0, -0.015, 0.0)).with_rotation(tilt)),
    ));
    let (marks, cones) = layout(cars);
    let (white, orange) = (wardrobe.paint(matt([225, 225, 215])), wardrobe.paint(matt([236, 96, 28])));
    let mark = wardrobe.meshes.add(Cuboid::from_size(MARK));
    for (at, turn) in marks {
        let place = Transform::from_translation(tilt * at).with_rotation(tilt * Quat::from_rotation_y(turn));
        commands.spawn((Laid, Mesh3d(mark.clone()), MeshMaterial3d(white.clone()), Placed::from(place)));
    }
    let cone = wardrobe.meshes.add(Cone { radius: CONE.1, height: CONE.0 });
    for at in cones {
        let place = Transform::from_translation(at + Vec3::Y * 0.5 * CONE.0);
        commands.spawn((Laid, Mesh3d(cone.clone()), MeshMaterial3d(orange.clone()), Placed::from(place)));
    }
}
