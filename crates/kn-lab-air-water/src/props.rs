//! What a bench shows beside its world's bodies, drawn afresh every frame from where the solver has it: its loose parts
//! as boxes, a hull's own shell, a patch of its water (see-through, so what is under it shows) going along with the
//! craft, the ford's road and bed, and a row of stakes past which the moving craft run. Only for looking.

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use kn_shell::draw::{f32_of, flat_mesh};

use crate::look::transform;
use crate::rig::Rig;
use crate::scenery::{GRID, Scenery, grid, shades, spawn_mesh};
use crate::sim::Lab;

/// The benches' water, trough and crest, and the rise between them, m.
const WATER: ([f32; 3], [f32; 3], f32) = ([0.07, 0.26, 0.36], [0.45, 0.68, 0.74], 0.25);
/// How much of what is under the water shows.
const CLEAR: f32 = 0.55;
/// The stakes: how far apart along the course, m, how many, and how far to its side, m.
const STAKES: (f32, u32, f32) = (10.0, 300, 12.0);

/// A loose part, by its place in the bench's list.
#[derive(Component)]
pub(crate) struct Part(usize);

/// The bench's hull, drawn from its own shell.
#[derive(Component)]
pub(crate) struct Hull;

/// The bench's water.
#[derive(Component)]
pub(crate) struct Water;

/// Clears the bench's props when it is built again, and lays the ground and stakes and makes room for the rest.
pub(crate) fn lay(
    mut commands: Commands,
    lab: Res<Lab>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    if !lab.drawn || lab.laid {
        return;
    }
    let paint = StandardMaterial { base_color: Color::srgb(0.84, 0.36, 0.25), perceptual_roughness: 0.6, ..default() };
    let cube = meshes.add(Cuboid::new(1.0, 1.0, 1.0));
    let painted = materials.add(paint.clone());
    for (i, (size, pose)) in lab.rig.parts().iter().enumerate() {
        let place = transform(pose).with_scale(size.as_vec3());
        commands.spawn((Scenery, Part(i), Mesh3d(cube.clone()), MeshMaterial3d(painted.clone()), place));
    }
    if !lab.rig.hull().is_empty() {
        let hull = meshes.add(shell(&lab.rig));
        let both = StandardMaterial { cull_mode: None, double_sided: true, ..paint };
        commands.spawn((Scenery, Hull, Mesh3d(hull), MeshMaterial3d(materials.add(both))));
    }
    if lab.rig.ground(0.0, 0.0).is_some() {
        let (corner, step) = (Vec2::new(-12.0, -14.0), Vec2::new(1.0, 0.36));
        let (positions, indices) = grid(corner, step, &|x, z| lab.rig.ground(x, z).unwrap_or(0.0));
        let colours = shades(&positions, ([0.36, 0.31, 0.24], [0.45, 0.45, 0.43]), (-1.2, 0.0));
        spawn_mesh(&mut commands, (&mut meshes, &mut materials), (positions, indices, colours));
    }
    if lab.rig.followed().is_some() {
        let (apart, count, aside) = STAKES;
        let stake = meshes.add(Cuboid::new(0.15, 2.0, 0.15));
        let white = materials.add(StandardMaterial { base_color: Color::srgb(0.95, 0.9, 0.5), ..default() });
        for i in 0..count {
            let at = Vec3::new(apart * f32_of(f64::from(i)) - 50.0, 0.5, -aside);
            let place = Transform::from_translation(at);
            commands.spawn((Scenery, Mesh3d(stake.clone()), MeshMaterial3d(white.clone()), place));
        }
    }
    if let Some((positions, indices, colours)) = patch(&lab.rig) {
        let mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
            .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
            .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colours)
            .with_inserted_indices(Indices::U32(indices));
        let clear = StandardMaterial {
            base_color: Color::srgba(1.0, 1.0, 1.0, CLEAR),
            unlit: true,
            alpha_mode: AlphaMode::Blend,
            cull_mode: None,
            double_sided: true,
            ..default()
        };
        commands.spawn((Scenery, Water, Mesh3d(meshes.add(mesh)), MeshMaterial3d(materials.add(clear))));
    }
}

/// The bench's hull as a mesh.
fn shell(rig: &Rig) -> Mesh {
    let positions: Vec<[f32; 3]> = rig.hull().iter().flatten().map(|v| v.as_vec3().to_array()).collect();
    let indices = (0..u32::try_from(positions.len()).unwrap_or(0)).collect();
    flat_mesh(positions, indices)
}

/// A mesh's positions, indices and colours.
type Drawing = (Vec<[f32; 3]>, Vec<u32>, Vec<[f32; 4]>);

/// The water round the bench's craft; none on a dry bench.
fn patch(rig: &Rig) -> Option<Drawing> {
    let _ = rig.water(0.0, 0.0)?;
    let (middle, back) = rig.view()?;
    let step = (2.6 * back / f32_of(f64::from(GRID))).max(0.1);
    // Kept to whole steps, so that the grid stands still on the water while the craft goes over it.
    let half = 0.5 * step * f32_of(f64::from(GRID));
    let mut corner = Vec2::new((middle.x / step).round() * step - half, (middle.z / step).round() * step - half);
    let mut steps = Vec2::splat(step);
    if matches!(rig, Rig::Ford(_)) {
        // Only as wide as the road laid under it.
        (corner, steps) = (Vec2::new(-12.0, -14.0), Vec2::new(1.0, 0.35));
    }
    let (positions, indices) = grid(corner, steps, &|x, z| rig.water(x, z).unwrap_or(0.0));
    let (low, high, range) = WATER;
    let colours = shades(&positions, (low, high), (-range, range));
    Some((positions, indices, colours))
}

/// Moves the parts, the hull and the water to where the bench has them.
pub(crate) fn sync(
    lab: Res<Lab>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut parts: Query<(&Part, &mut Transform)>,
    hull: Query<&Mesh3d, With<Hull>>,
    water: Query<&Mesh3d, With<Water>>,
) {
    if !lab.laid {
        return;
    }
    let boxes = lab.rig.parts();
    for (part, mut t) in &mut parts {
        if let Some((size, pose)) = boxes.get(part.0) {
            *t = transform(pose).with_scale(size.as_vec3());
        }
    }
    if let Ok(handle) = hull.single()
        && let Some(mut mesh) = meshes.get_mut(handle)
    {
        *mesh = shell(&lab.rig);
    }
    if let Ok(handle) = water.single()
        && let Some((positions, _, colours)) = patch(&lab.rig)
        && let Some(mut mesh) = meshes.get_mut(handle)
    {
        mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
        mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, colours);
    }
}
