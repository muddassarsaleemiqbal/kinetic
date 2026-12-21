//! What the monster scenes stand on, drawn (the benches' water and ground are [`crate::props`]'s): the sea's surface, its heights set again every frame from the scene's own ocean
//! (the scene's surface at its last 60 Hz frame); the ridge the aircraft fly over; and the trucks' road with its
//! ford and puddles. Only for looking: the craft feel the scene's own water and ground, never these meshes.

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::draw::f32_of;
use kn_stress::air_water::{AirWaterKind, COAST, Ridge, waters};

use crate::rig::Rig;
use crate::sim::Lab;

/// The sea's grid: points on a side.
pub(crate) const GRID: u32 = 80;
/// How far the sea and the ridge reach past the bodies, m.
const MARGIN: f32 = 300.0;
/// The sea's colours, trough and crest.
const WATER: ([f32; 3], [f32; 3]) = ([0.08, 0.2, 0.3], [0.55, 0.66, 0.7]);

/// Something laid under a scene.
#[derive(Component)]
pub(crate) struct Scenery;

/// The sea's mesh and its corner and step, m.
#[derive(Resource, Default)]
pub(crate) struct Sea {
    mesh: Option<Handle<Mesh>>,
    corner: Vec2,
    step: Vec2,
}

/// A grid of `GRID` points a side from `corner` by `step`, its heights `height(x, z)`: positions and indices.
pub(crate) fn grid(corner: Vec2, step: Vec2, height: &dyn Fn(f64, f64) -> f64) -> (Vec<[f32; 3]>, Vec<u32>) {
    let mut positions = Vec::new();
    for j in 0..GRID {
        for i in 0..GRID {
            let (x, z) = (corner.x + step.x * f32_of(f64::from(i)), corner.y + step.y * f32_of(f64::from(j)));
            positions.push([x, f32_of(height(f64::from(x), f64::from(z))), z]);
        }
    }
    let mut indices = Vec::new();
    for j in 0..GRID - 1 {
        for i in 0..GRID - 1 {
            let a = j * GRID + i;
            indices.extend([a, a + GRID, a + 1, a + 1, a + GRID, a + GRID + 1]);
        }
    }
    (positions, indices)
}

/// Each point's colour between `low` and `high` by its height over `range` (m).
pub(crate) fn shades(positions: &[[f32; 3]], (low, high): ([f32; 3], [f32; 3]), range: (f32, f32)) -> Vec<[f32; 4]> {
    positions
        .iter()
        .map(|p| {
            let t = ((p[1] - range.0) / (range.1 - range.0).max(1e-3)).clamp(0.0, 1.0);
            [low[0] + (high[0] - low[0]) * t, low[1] + (high[1] - low[1]) * t, low[2] + (high[2] - low[2]) * t, 1.0]
        })
        .collect()
}

/// An unlit mesh of `positions`, `indices` and `colours`, laid as scenery.
pub(crate) fn spawn_mesh(
    commands: &mut Commands,
    (meshes, materials): (&mut Assets<Mesh>, &mut Assets<StandardMaterial>),
    (positions, indices, colours): (Vec<[f32; 3]>, Vec<u32>, Vec<[f32; 4]>),
) -> Handle<Mesh> {
    let mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colours)
        .with_inserted_indices(Indices::U32(indices));
    let handle = meshes.add(mesh);
    let material = materials.add(StandardMaterial {
        base_color: Color::WHITE,
        unlit: true,
        cull_mode: None,
        double_sided: true,
        ..default()
    });
    commands.spawn((Scenery, Mesh3d(handle.clone()), MeshMaterial3d(material)));
    handle
}

/// A flat box from `lo` to `hi` in `colour`, laid as scenery.
fn slab(
    commands: &mut Commands,
    (meshes, materials): (&mut Assets<Mesh>, &mut Assets<StandardMaterial>),
    (lo, hi): (Vec3, Vec3),
    colour: Color,
) {
    let size = (hi - lo).max(Vec3::splat(0.01));
    commands.spawn((
        Scenery,
        Mesh3d(meshes.add(Cuboid::new(size.x, size.y, size.z))),
        MeshMaterial3d(materials.add(StandardMaterial { base_color: colour, perceptual_roughness: 0.9, ..default() })),
        Transform::from_translation((lo + hi) * 0.5),
    ));
}

/// Lays the scene's sea, ridge and road once its bodies are drawn.
pub(crate) fn lay(
    mut commands: Commands,
    mut lab: ResMut<Lab>,
    mut sea: ResMut<Sea>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    if !lab.drawn || lab.laid {
        return;
    }
    lab.laid = true;
    sea.mesh = None;
    let (lo, hi) = lab.span;
    let Rig::Scene(scene) = &lab.rig else { return };
    let coast = lab.kind == AirWaterKind::Coast;
    if let Some(ocean) = scene.sea() {
        // On the coast the sea is under the boats, the ship and the helicopters, south of the road.
        let top = if coast { f32_of(COAST[3].z) - 50.0 } else { hi.z + MARGIN };
        let (corner, far) = (Vec2::new(lo.x - MARGIN, lo.z - MARGIN), Vec2::new(hi.x + MARGIN, top));
        let step = (far - corner) / f32_of(f64::from(GRID - 1));
        let frame = ocean.frame();
        let (positions, indices) = grid(corner, step, &|x, z| frame.surface(x, z).height);
        let colours = shades(&positions, WATER, (-3.0, 3.0));
        sea.mesh = Some(spawn_mesh(&mut commands, (&mut meshes, &mut materials), (positions, indices, colours)));
        (sea.corner, sea.step) = (corner, step);
    }
    if matches!(lab.kind, AirWaterKind::Aircraft | AirWaterKind::Coast) {
        let ridge = Ridge { origin: DVec3::ZERO, wind: DVec3::ZERO };
        let south = if coast { f32_of(COAST[4].z) - 1_000.0 } else { lo.z - MARGIN - 600.0 };
        let corner = Vec2::new(-3_000.0, south);
        let step = Vec2::new(7_000.0, hi.z + MARGIN + 600.0 - south) / f32_of(f64::from(GRID - 1));
        let (positions, indices) = grid(corner, step, &|x, _| ridge.ground(x));
        let colours = shades(&positions, ([0.3, 0.42, 0.25], [0.55, 0.5, 0.4]), (0.0, 150.0));
        spawn_mesh(&mut commands, (&mut meshes, &mut materials), (positions, indices, colours));
    }
    if matches!(lab.kind, AirWaterKind::Vehicles | AirWaterKind::Coast) {
        let origin = if coast { COAST[3].as_vec3() } else { Vec3::ZERO };
        let (near, far) = (origin.z - 20.0, origin.z + 90.0 * f32_of(f64::from(lab.scale)) + 20.0);
        let road = (Vec3::new(origin.x + 200.0, -0.3, near), Vec3::new(origin.x + 460.0, 0.0, far));
        slab(&mut commands, (&mut meshes, &mut materials), road, Color::srgb(0.32, 0.32, 0.3));
        for ([a, b], depth) in waters() {
            let span =
                (Vec3::new(origin.x + f32_of(a), -0.02, near), Vec3::new(origin.x + f32_of(b), f32_of(depth), far));
            slab(&mut commands, (&mut meshes, &mut materials), span, Color::srgb(0.25, 0.38, 0.5));
        }
    }
}

/// Sets the sea's heights from the scene's ocean every frame.
pub(crate) fn waves(lab: Res<Lab>, sea: Res<Sea>, mut meshes: ResMut<Assets<Mesh>>) {
    let (Rig::Scene(scene), Some(handle)) = (&lab.rig, sea.mesh.as_ref()) else { return };
    let Some(ocean) = scene.sea() else { return };
    let Some(mut mesh) = meshes.get_mut(handle) else { return };
    let frame = ocean.frame();
    let (positions, _) = grid(sea.corner, sea.step, &|x, z| frame.surface(x, z).height);
    let colours = shades(&positions, WATER, (-3.0, 3.0));
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, colours);
}
