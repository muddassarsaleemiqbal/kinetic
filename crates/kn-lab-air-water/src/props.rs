//! What a bench shows beside its world's bodies: a hull's own shell and a patch of its water (see-through, so what is
//! under it shows) going along with the craft, made afresh every beat from where the solver has them; the ford's road and
//! bed; and a row of stakes past which the moving craft run. Only for looking.

use bevy::math::DVec2;
use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::Shape;
use kn_shell::draw::{f32_of, flat_mesh};
use kn_shell::{Dress, Leap, Placed, Slim, Wardrobe};
use kn_stress::air_water::{Lane, Logjam, Washout};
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

/// A stake's own size, m.
const STAKE: DVec3 = DVec3::new(0.15, 2.0, 0.15);

/// Half the dry field's side, m.
const FIELD: f64 = 24.0;

/// The fields' height: 5 cm over the ground the helicopter's world has.
const HIGH: f32 = 0.05;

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
    if matches!(lab.rig, Rig::Airstrip(_)) {
        spawn_mesh(&mut commands, (&mut meshes, &mut materials), DVec2::ZERO, fields());
    }
    if let Rig::Helipad(rig) = &lab.rig
        && lab.rig.water(0.0, 0.0).is_none()
    {
        spawn_mesh(&mut commands, (&mut meshes, &mut materials), DVec2::ZERO, fields());
        if rig.dust().is_some() {
            spawn_mesh(
                &mut commands,
                (&mut meshes, &mut materials),
                DVec2::splat(-FIELD),
                field(rig.lane == Lane::Snow),
            );
        }
    }
    if lab.rig.followed().is_some() {
        let (apart, count, aside) = STAKES;
        let stake = meshes.add(Cuboid::new(f32_of(STAKE.x), f32_of(STAKE.y), f32_of(STAKE.z)));
        let white = materials.add(StandardMaterial { base_color: Color::srgb(0.95, 0.9, 0.5), ..default() });
        // A 0.15 m post is under a pixel across from a few hundred metres away, where the course's far end stands, and
        // would be hit by some of a pixel's samples in one frame and none in the next (MS-19): `Slim` widens it.
        let slim = Slim::of(&Shape::cuboid(STAKE));
        for i in 0..count {
            let place = Placed::at(DVec3::new(apart * f64::from(i) - 50.0, 0.5, -aside));
            let stake = (Scenery, Mesh3d(stake.clone()), MeshMaterial3d(white.clone()), place);
            match slim {
                Some(slim) => commands.spawn((stake, slim)),
                None => commands.spawn(stake),
            };
        }
    }
}

/// The dry field the helicopter settles over, of silt, or the one under snow.
fn field(snowed: bool) -> (Vec<[f32; 3]>, Vec<u32>, Vec<[f32; 4]>) {
    let wide = f32_of(2.0 * FIELD);
    let at = [[0.0, 0.0], [0.0, wide], [wide, wide], [wide, 0.0]].map(|[x, z]| [x, HIGH, z]);
    (at.to_vec(), vec![0, 1, 2, 0, 2, 3], vec![if snowed { [0.9, 0.92, 0.95, 1.0] } else { [0.62, 0.53, 0.4, 1.0] }; 4])
}

/// The country round the helicopter's strip as its pilot sees it from 150 m, by which it is seen to fly on and to sink: fields a
/// hundred metres across, each in one of a few greens and browns.
fn fields() -> (Vec<[f32; 3]>, Vec<u32>, Vec<[f32; 4]>) {
    let crops = [[0.24, 0.36, 0.17], [0.33, 0.42, 0.2], [0.46, 0.44, 0.27], [0.29, 0.4, 0.24], [0.39, 0.33, 0.23]];
    let (mut at, mut faces, mut colours) = (Vec::new(), Vec::new(), Vec::new());
    let mut first = 0_u32;
    for (i, k) in (-10_i16..39).flat_map(|i| (-19_i16..19).map(move |k| (i, k))) {
        // The strip and its stakes keep their concrete.
        if (-1..1).contains(&k) {
            continue;
        }
        let (x, z) = (100.0 * f32::from(i), 100.0 * f32::from(k));
        at.extend([[x, z], [x, z + 100.0], [x + 100.0, z + 100.0], [x + 100.0, z]].map(|[x, z]| [x, HIGH, z]));
        faces.extend([0, 1, 2, 0, 2, 3].map(|v| first.saturating_add(v)));
        first = first.saturating_add(4);
        let which = usize::from((i.wrapping_mul(7) ^ k.wrapping_mul(13)).rem_euclid(5).unsigned_abs());
        let [r, g, b] = crops.get(which).copied().unwrap_or([0.3; 3]);
        colours.extend([[r, g, b, 1.0]; 4]);
    }
    (at, faces, colours)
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

/// The sand's.
pub(crate) fn earth(wardrobe: &mut Wardrobe) -> Handle<StandardMaterial> {
    wardrobe.materials.add(StandardMaterial { unlit: true, cull_mode: None, double_sided: true, ..default() })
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

/// The sand under the bench's craft as it has left it, and the corner it is laid from; none on a bench with none.
pub(crate) fn sand(rig: &Rig) -> Option<(DVec2, Mesh)> {
    let _ = rig.sand(0.0, 0.0)?;
    let (middle, _) = rig.view()?;
    let step = DVec2::new(0.25, 0.125);
    let corner = DVec2::new(middle.x, middle.z) - 0.5 * f64::from(GRID) * step;
    let (positions, indices) = grid(corner, step, &|x, z| rig.sand(x, z).unwrap_or(0.0));
    // Lit by its own light, it shows a mark by how far each point lies under what is round it.
    let deep = |i: usize| {
        let row = usize::try_from(GRID).unwrap_or(1);
        let high = |n: Option<usize>| n.and_then(|n| positions.get(n)).map_or(0.0, |p| p[1]);
        let round = 0.5
            * (high(i.checked_sub(4 * row).or(Some(i)))
                + high(Some(i + 4 * row).filter(|n| *n < positions.len()).or(Some(i))));
        (12.0 * (round - high(Some(i)))).clamp(0.0, 0.6)
    };
    let colours = (0..positions.len())
        .map(|i| [0.70, 0.61, 0.45].map(|c| c * (1.0 - deep(i))))
        .map(|[r, g, b]| [r, g, b, 1.0])
        .collect();
    Some((corner, coloured_mesh(positions, indices, colours)))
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
    if matches!(rig, Rig::Ford(_) | Rig::Frozen(_)) {
        // Only as wide as the road laid under it.
        (corner, steps) = (DVec2::new(-12.0, -14.0), DVec2::new(1.0, 0.35));
    }
    if matches!(rig, Rig::Washout(_)) {
        // From bank to bank, as long as the bed under it.
        let half = DVec2::from_array(Washout::HALF);
        (corner, steps) = (-half, half * (2.0 / f64::from(GRID - 1)));
    }
    if matches!(rig, Rig::Logjam(_)) {
        // From bank to bank, as long as they stand.
        let (from, far) = Logjam::REACH;
        (corner, steps) = (DVec2::from_array(from), DVec2::from_array(far) / f64::from(GRID - 1));
    }
    if matches!(rig, Rig::Slipway(_)) {
        // Round the ramp, down from its waterline.
        (corner, steps) = (DVec2::new(-36.0, -9.0), DVec2::new(36.0 / f64::from(GRID - 1), 18.0 / f64::from(GRID)));
    }
    let (positions, indices) = grid(corner, steps, &|x, z| rig.water(x, z).unwrap_or(0.0));
    let (low, high, range) = WATER;
    let colours = shades(&positions, (low, high), (-range, range));
    Some((corner, coloured_mesh(positions, indices, colours)))
}
