//! What a bench shows beside its world's bodies, drawn afresh every frame from where the solver has it: its loose parts
//! as boxes, a hull's own shell, a patch of its water (see-through, so what is under it shows) going along with the
//! craft, the ford's road and bed, and a row of stakes past which the moving craft run. Only for looking.

use bevy::asset::RenderAssetUsages;
use bevy::math::DVec2;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::Placed;
use kn_shell::draw::flat_mesh;

use crate::rig::Rig;
use crate::scenery::{GRID, Scenery, grid, laid, shades, spawn_mesh};
use crate::sim::Lab;

/// The benches' water, trough and crest, and the rise between them, m.
const WATER: ([f32; 3], [f32; 3], f32) = ([0.07, 0.26, 0.36], [0.45, 0.68, 0.74], 0.25);
/// How much of what is under the water shows.
const CLEAR: f32 = 0.55;
/// The stakes: how far apart along the course, m, how many, and how far to its side, m.
const STAKES: (f64, u32, f64) = (10.0, 300, 12.0);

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
        let place = Placed::of(pose).scaled(size.as_vec3());
        commands.spawn((Scenery, Part(i), Mesh3d(cube.clone()), MeshMaterial3d(painted.clone()), place));
    }
    if !lab.rig.hull().is_empty() {
        let hull = meshes.add(shell(&lab.rig));
        let both = StandardMaterial { cull_mode: None, double_sided: true, ..paint };
        commands.spawn((Scenery, Hull, Mesh3d(hull), MeshMaterial3d(materials.add(both)), stand(&lab.rig)));
    }
    if lab.rig.ground(0.0, 0.0).is_some() {
        let corner = DVec2::new(-12.0, -14.0);
        let (positions, indices) = grid(corner, DVec2::new(1.0, 0.36), &|x, z| lab.rig.ground(x, z).unwrap_or(0.0));
        let colours = shades(&positions, ([0.36, 0.31, 0.24], [0.45, 0.45, 0.43]), (-1.2, 0.0));
        spawn_mesh(&mut commands, (&mut meshes, &mut materials), corner, (positions, indices, colours));
    }
    if lab.rig.followed().is_some() {
        let (apart, count, aside) = STAKES;
        let stake = meshes.add(Cuboid::new(0.15, 2.0, 0.15));
        let white = materials.add(StandardMaterial { base_color: Color::srgb(0.95, 0.9, 0.5), ..default() });
        for i in 0..count {
            let place = Placed::at(DVec3::new(apart * f64::from(i) - 50.0, 0.5, -aside));
            commands.spawn((Scenery, Mesh3d(stake.clone()), MeshMaterial3d(white.clone()), place));
        }
    }
    if let Some((corner, (positions, indices, colours))) = patch(&lab.rig) {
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
        commands.spawn((Scenery, Water, Mesh3d(meshes.add(mesh)), MeshMaterial3d(materials.add(clear)), laid(corner)));
    }
}

/// Where the bench's hull is.
fn stand(rig: &Rig) -> Placed {
    Placed::at(rig.followed().unwrap_or(DVec3::ZERO))
}

/// The bench's hull as a mesh, its points from where it is.
fn shell(rig: &Rig) -> Mesh {
    let at = stand(rig).position;
    let positions: Vec<[f32; 3]> = rig.hull().iter().flatten().map(|v| (*v - at).as_vec3().to_array()).collect();
    let indices = (0..u32::try_from(positions.len()).unwrap_or(0)).collect();
    flat_mesh(positions, indices)
}

/// A mesh's positions, indices and colours.
type Drawing = (Vec<[f32; 3]>, Vec<u32>, Vec<[f32; 4]>);

/// The water round the bench's craft, and the corner it is laid from; none on a dry bench.
fn patch(rig: &Rig) -> Option<(DVec2, Drawing)> {
    let _ = rig.water(0.0, 0.0)?;
    let (middle, back) = rig.view()?;
    let step = (2.6 * back / f64::from(GRID)).max(0.1);
    // Kept to whole steps, so that the grid stands still on the water while the craft goes over it.
    let half = 0.5 * step * f64::from(GRID);
    let mut corner = DVec2::new((middle.x / step).round() * step - half, (middle.z / step).round() * step - half);
    let mut steps = DVec2::splat(step);
    if matches!(rig, Rig::Ford(_)) {
        // Only as wide as the road laid under it.
        (corner, steps) = (DVec2::new(-12.0, -14.0), DVec2::new(1.0, 0.35));
    }
    let (positions, indices) = grid(corner, steps, &|x, z| rig.water(x, z).unwrap_or(0.0));
    let (low, high, range) = WATER;
    let colours = shades(&positions, (low, high), (-range, range));
    Some((corner, (positions, indices, colours)))
}

/// Only the hull, and only the water.
type TheHull = (With<Hull>, Without<Part>);
type TheWater = (With<Water>, Without<Hull>, Without<Part>);

/// Moves the parts, the hull and the water to where the bench has them.
pub(crate) fn sync(
    lab: Res<Lab>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut parts: Query<(&Part, &mut Placed)>,
    mut hull: Query<(&Mesh3d, &mut Placed), TheHull>,
    mut water: Query<(&Mesh3d, &mut Placed), TheWater>,
) {
    if !lab.laid {
        return;
    }
    let boxes = lab.rig.parts();
    for (part, mut t) in &mut parts {
        if let Some((size, pose)) = boxes.get(part.0) {
            *t = Placed::of(pose).scaled(size.as_vec3());
        }
    }
    if let Ok((handle, mut place)) = hull.single_mut()
        && let Some(mut mesh) = meshes.get_mut(handle)
    {
        *place = stand(&lab.rig);
        *mesh = shell(&lab.rig);
    }
    if let Ok((handle, mut place)) = water.single_mut()
        && let Some((corner, (positions, _, colours))) = patch(&lab.rig)
        && let Some(mut mesh) = meshes.get_mut(handle)
    {
        *place = laid(corner);
        mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
        mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, colours);
    }
}
