//! What a bench shows beside its world's bodies: a hull's own shell and a patch of its water (see-through, so what is
//! under it shows) going along with the craft, made afresh every beat from where the solver has them; the ford's road and
//! bed; and a row of stakes past which the moving craft run. Only for looking.

use bevy::math::DVec2;
use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::Shape;
use kn_shell::draw::flat_mesh;
use kn_shell::{Dress, Leap, Placed, Wardrobe};
use kn_units::Meters;

use crate::rig::Rig;
use crate::scenery::{GRID, Scenery, coloured_mesh, grid, shades, spawn_mesh};
use crate::sim::Lab;

/// The benches' water, trough and crest, and the rise between them, m.
const WATER: ([f32; 3], [f32; 3], f32) = ([0.07, 0.26, 0.36], [0.45, 0.68, 0.74], 0.25);
/// How much of what is under the water shows.
const CLEAR: f32 = 0.55;
/// The stakes: how far apart along the course, m, how many, and how far to its side, m.
const STAKES: (f64, u32, f64) = (10.0, 300, 12.0);

/// Lays the ground and the stakes of a bench just built.
pub(crate) fn lay(
    mut commands: Commands,
    lab: Res<Lab>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    if !lab.drawn || lab.laid {
        return;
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
}

/// The hull's paint, on a mesh it is about to be given ([`shell`]): seen from inside too.
pub(crate) fn hull(wardrobe: &mut Wardrobe) -> Dress {
    let paint = wardrobe.materials.add(StandardMaterial {
        base_color: Color::srgb(0.84, 0.36, 0.25),
        perceptual_roughness: 0.6,
        cull_mode: None,
        double_sided: true,
        ..default()
    });
    Dress { mesh: Handle::default(), paint, mark: None, leap: Leap::default() }
}

/// A rotor's disc, a drum one wide along its own `x`, that covers this share of what is behind it.
pub(crate) fn disc(wardrobe: &mut Wardrobe, covers: f32, rgb: [u8; 3]) -> Dress {
    let half = Meters::new(0.5);
    let mesh = wardrobe.shape(Shape::Cylinder { radius: half, half_length: half });
    let [r, g, b] = rgb.map(|c| f32::from(c) / 255.0);
    let paint = wardrobe.materials.add(StandardMaterial {
        base_color: Color::srgba(r, g, b, covers),
        unlit: true,
        alpha_mode: AlphaMode::Blend,
        ..default()
    });
    Dress { mesh, paint, mark: None, leap: Leap::default() }
}

/// The water's: some of what is under it shows.
pub(crate) fn clear(wardrobe: &mut Wardrobe) -> Handle<StandardMaterial> {
    wardrobe.materials.add(StandardMaterial {
        base_color: Color::srgba(1.0, 1.0, 1.0, CLEAR),
        unlit: true,
        alpha_mode: AlphaMode::Blend,
        cull_mode: None,
        double_sided: true,
        ..default()
    })
}

/// Where the bench's hull is.
pub(crate) fn stand(rig: &Rig) -> Placed {
    Placed::at(rig.followed().unwrap_or(DVec3::ZERO))
}

/// The bench's hull as a mesh, its points from where it is.
pub(crate) fn shell(rig: &Rig) -> Mesh {
    let at = stand(rig).position;
    let positions: Vec<[f32; 3]> = rig.hull().iter().flatten().map(|v| (*v - at).as_vec3().to_array()).collect();
    let indices = (0..u32::try_from(positions.len()).unwrap_or(0)).collect();
    flat_mesh(positions, indices)
}

/// The water round the bench's craft, and the corner it is laid from; none on a dry bench.
pub(crate) fn patch(rig: &Rig) -> Option<(DVec2, Mesh)> {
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
    Some((corner, coloured_mesh(positions, indices, colours)))
}
