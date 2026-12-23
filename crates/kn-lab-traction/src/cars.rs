//! Bench 2's ground, and bench 8's slope, drawn once when it is built: the asphalt at its slope, marks along it and across it that show its
//! speed, the lane change's cones and the skidpad's circle.

use bevy::prelude::*;
use kn_shell::draw::{cone, f32_of};
use kn_shell::{Placed, Wardrobe};
use kn_stress::traction::bench::car::Cars;

use crate::look::{Laid, matt};
use crate::sim::{Lab, Rig};

/// The asphalt's side, m.
const ROAD: f32 = 4e3;
/// The side of what bench 8's tipper is parked on, m.
const PARK: f32 = 60.0;
/// The quay wall's height and where the water stands, m, under the quay's top.
const WALL: f32 = 3.0;
const WATER: f32 = -0.75;
/// Between two marks along the road and round the circle, m; how many along it, and a mark's length and width.
const EVERY: f64 = 6.0;
const MARKS: u32 = 120;
const MARK: Vec3 = Vec3::new(2.0, 0.01, 0.12);
/// How wide a speed bump is, m.
const BUMP: f32 = 7.0;
/// How wide the kerb is, m.
const KERB: f32 = 0.3;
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
        (0..MARKS)
            .take_while(|k| cars.edge().is_none_or(|x| EVERY * f64::from(*k) + 1.5 < x))
            .map(|k| (Vec3::new(f32_of(EVERY * f64::from(k)), 0.0, 6.0), 0.0))
            .collect()
    };
    let cones = cars.cones_at().map_or_else(Vec::new, |(lanes, along)| {
        lanes.iter().flat_map(|l| l.cones()).map(|[x, z]| Vec3::new(f32_of(x + along), 0.0, f32_of(z))).collect()
    });
    (marks, cones)
}

/// Draws the ground of a bench just built.
pub(crate) fn draw(mut commands: Commands, lab: Res<Lab>, mut wardrobe: Wardrobe) {
    if let Rig::Tipper(tipper) = &lab.rig {
        let tilt = Quat::from_rotation_x(f32_of(tipper.parked().slope));
        let road = wardrobe.paint(matt([96, 96, 100]));
        commands.spawn((
            Laid,
            Mesh3d(wardrobe.meshes.add(Cuboid::new(PARK, 0.02, PARK))),
            MeshMaterial3d(road),
            Placed::from(Transform::from_translation(tilt * Vec3::Y * -0.015).with_rotation(tilt)),
        ));
        return;
    }
    let Rig::Cars(cars) = &lab.rig else { return };
    let tilt = Quat::from_rotation_z(f32_of(cars.slope()));
    let road = wardrobe.paint(matt([96, 96, 100]));
    // At a quay the asphalt ends, its wall under it, and the water lies beyond.
    let edge = cars.edge().map(f32_of);
    let back = edge.map_or(0.0, |x| x - 0.5 * ROAD);
    commands.spawn((
        Laid,
        Mesh3d(wardrobe.meshes.add(Cuboid::new(ROAD, 0.02, ROAD))),
        MeshMaterial3d(road),
        Placed::from(Transform::from_translation(tilt * Vec3::new(back, -0.015, 0.0)).with_rotation(tilt)),
    ));
    if let Some(edge) = edge {
        let wall = wardrobe.paint(matt([128, 126, 120]));
        let water = wardrobe.paint(matt([38, 78, 96]));
        commands.spawn((
            Laid,
            Mesh3d(wardrobe.meshes.add(Cuboid::new(0.4, WALL, ROAD))),
            MeshMaterial3d(wall),
            Placed::from(Transform::from_xyz(edge - 0.21, -0.03 - 0.5 * WALL, 0.0)),
        ));
        commands.spawn((
            Laid,
            Mesh3d(wardrobe.meshes.add(Cuboid::new(ROAD, 0.02, ROAD))),
            MeshMaterial3d(water),
            Placed::from(Transform::from_xyz(edge + 0.5 * ROAD, WATER, 0.0)),
        ));
    }
    if let Some((at, [high, long, round])) = cars.bumps() {
        // Each bump is the back of a cylinder sunk into the road.
        let [high, long, round] = [high, long, round].map(f32_of);
        let shape = Extrusion::new(CircularSegment::from_radians(round, 2.0 * libm::asinf(0.5 * long / round)), BUMP);
        let (back, paint) = (wardrobe.meshes.add(shape), wardrobe.paint(matt([214, 176, 46])));
        for x in at {
            let place = Transform::from_xyz(f32_of(x) + 0.5 * long, high - round, 0.0);
            commands.spawn((Laid, Mesh3d(back.clone()), MeshMaterial3d(paint.clone()), Placed::from(place)));
        }
    }
    if let Some(([from, to], high)) = cars.kerb() {
        // The stone lies outside its face, on the right.
        let along = to - from;
        let size = Vec3::new(f32_of(along.length()), f32_of(high), KERB);
        let turn = Quat::from_rotation_y(-libm::atan2f(f32_of(along.z), f32_of(along.x)));
        let middle = (0.5 * (from + to)).as_vec3() + turn * Vec3::Z * (0.5 * KERB) + Vec3::Y * (0.5 * size.y);
        let (stone, paint) = (wardrobe.meshes.add(Cuboid::from_size(size)), wardrobe.paint(matt([176, 172, 164])));
        let place = Transform::from_translation(middle).with_rotation(turn);
        commands.spawn((Laid, Mesh3d(stone), MeshMaterial3d(paint), Placed::from(place)));
    }
    let (marks, cones) = layout(cars);
    let (white, orange) = (wardrobe.paint(matt([225, 225, 215])), wardrobe.paint(matt([236, 96, 28])));
    let mark = wardrobe.meshes.add(Cuboid::from_size(MARK));
    for (at, turn) in marks {
        let place = Transform::from_translation(tilt * at).with_rotation(tilt * Quat::from_rotation_y(turn));
        commands.spawn((Laid, Mesh3d(mark.clone()), MeshMaterial3d(white.clone()), Placed::from(place)));
    }
    let cone = wardrobe.meshes.add(cone([CONE.1, CONE.0]));
    for at in cones {
        let place = Transform::from_translation(at + Vec3::Y * 0.5 * CONE.0);
        commands.spawn((Laid, Mesh3d(cone.clone()), MeshMaterial3d(orange.clone()), Placed::from(place)));
    }
}
