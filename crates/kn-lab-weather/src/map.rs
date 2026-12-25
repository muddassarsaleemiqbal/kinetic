//! The map: the weather grid's cells as a relief a thousandth of the island's size (a lab unit is a kilometre), its
//! height twelve times over and shaded by its slopes as under a low sun in the north-west, each cell coloured by the
//! overlay (`V`). The relief is made when the bench is built and its colours again each second, after a skip and when
//! the overlay changes.

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::Placed;
use kn_shell::draw::f32_of;

use crate::overlay::Overlay;
use crate::sim::Lab;

/// Map metres to a lab unit, and the heights' stretch.
const TO_UNITS: f64 = 1.0e-3;
const STRETCH: f64 = 12.0;

/// The shading's light: from the north-west, 35 degrees up (east, up, north), and the shade on flat ground and on a
/// slope facing straight away from it.
const LIGHT: [f64; 3] = [-0.579, 0.574, 0.579];
const FLAT: f64 = 0.85;
const AWAY: f64 = 0.35;

/// Frames between two colourings: a second at 60 fps.
const EVERY: u32 = 60;

/// The map's look: its overlay, its mesh and the build it was made for, with how the relief shades each cell.
#[derive(Resource, Default)]
pub(crate) struct MapLook {
    pub(crate) overlay: Overlay,
    mesh: Option<(Entity, Handle<Mesh>)>,
    material: Option<Handle<StandardMaterial>>,
    build: Option<u32>,
    shade: Vec<f32>,
    skipped: Option<(f64, f64)>,
    wait: u32,
}

/// Where (`east`, `north`) on the map at `height` above the sea is drawn: the map's middle at the origin, north
/// towards −z.
pub(crate) fn place(lab: &Lab, east: f64, north: f64, height: f64) -> DVec3 {
    let grid = lab.storm.weather().grid();
    let half = 0.5 * real(grid.size()) * grid.spacing().value();
    DVec3::new((east - half) * TO_UNITS, height * TO_UNITS * STRETCH, -(north - half) * TO_UNITS)
}

/// `n` as a real number.
pub(crate) fn real(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap_or(u32::MAX))
}

/// The ground's height above the sea in the cell holding (`east`, `north`), m.
pub(crate) fn ground(lab: &Lab, east: f64, north: f64) -> f64 {
    let grid = lab.storm.weather().grid();
    let (size, spacing) = (grid.size(), grid.spacing().value());
    let last = real(size.saturating_sub(1));
    let cell = |v: f64| {
        let x = (v / spacing).clamp(0.0, last);
        (0..size).find(|i| real(*i) + 1.0 > x).unwrap_or(0)
    };
    let index = cell(north).saturating_mul(size).saturating_add(cell(east));
    grid.grounds().get(index).map_or(0.0, |g| g.height.value())
}

/// The cells' places and their shading by their slopes under [`LIGHT`], and the triangles between them.
fn relief(lab: &Lab) -> (Vec<[f32; 3]>, Vec<f32>, Vec<u32>) {
    let grid = lab.storm.weather().grid();
    let (size, spacing) = (grid.size(), grid.spacing().value());
    let heights: Vec<f64> = grid.grounds().iter().map(|g| g.height.value()).collect();
    let at = |column: usize, row: usize| heights.get(row.saturating_mul(size).saturating_add(column)).copied();
    let mut positions = Vec::with_capacity(heights.len());
    let mut shade = Vec::with_capacity(heights.len());
    for (i, h) in heights.iter().enumerate() {
        let (column, row) = (i % size.max(1), i / size.max(1));
        let east = (real(column) + 0.5) * spacing;
        let north = (real(row) + 0.5) * spacing;
        positions.push(place(lab, east, north, *h).as_vec3().to_array());
        // The slope as drawn, by the neighbours either side (one side at an edge), the height stretched.
        let side = |less: Option<f64>, more: Option<f64>| {
            let (a, b) = (less.unwrap_or(*h), more.unwrap_or(*h));
            let gap = if less.is_some() && more.is_some() { 2.0 } else { 1.0 };
            STRETCH * (b - a) / (gap * spacing)
        };
        let up = |n: usize, last: usize| (n + 1 < last).then_some(n + 1);
        let de = side(column.checked_sub(1).and_then(|c| at(c, row)), up(column, size).and_then(|c| at(c, row)));
        let dn = side(row.checked_sub(1).and_then(|r| at(column, r)), up(row, size).and_then(|r| at(column, r)));
        let length = kn_math::det::sqrt(de * de + 1.0 + dn * dn);
        let [lx, ly, lz] = LIGHT;
        let lit = (-de * lx + ly - dn * lz) / length;
        // Flat ground (lit = 0.574) at FLAT, a slope facing away at AWAY, one facing the light brighter.
        shade.push(f32_of((AWAY + (FLAT - AWAY) * lit / ly).clamp(AWAY, 1.25)));
    }
    let n = u32::try_from(size).unwrap_or(0);
    let mut indices = Vec::new();
    for row in 0..n.saturating_sub(1) {
        for column in 0..n.saturating_sub(1) {
            let (a, b) = (row * n + column, (row + 1) * n + column);
            indices.extend([a, a + 1, b, a + 1, b + 1, b]);
        }
    }
    (positions, shade, indices)
}

/// Each cell's colour under `overlay`, shaded, as the linear RGB a vertex colour is read in.
fn colours(lab: &Lab, overlay: Overlay, shade: &[f32]) -> Vec<[f32; 4]> {
    let weather = lab.storm.weather();
    let light = crate::sky::daylight(lab);
    let grid = weather.grid();
    grid.cells()
        .iter()
        .zip(grid.grounds())
        .zip(weather.covers())
        .zip(shade)
        .map(|(((cell, ground), cover), s)| {
            let [r, g, b] = overlay.colour(cell, ground, cover);
            let s = s * light;
            Color::srgb((r * s).min(1.0), (g * s).min(1.0), (b * s).min(1.0)).to_linear().to_f32_array()
        })
        .collect()
}

/// Makes the relief when the bench was built, and colours it each second, after a skip or when `V` changes the
/// overlay.
pub(crate) fn draw(
    mut commands: Commands,
    keys: Res<ButtonInput<KeyCode>>,
    lab: Res<Lab>,
    mut look: ResMut<MapLook>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let mut now = false;
    if keys.just_pressed(KeyCode::KeyV) {
        look.overlay = look.overlay.next();
        now = true;
    }
    now |= look.skipped != lab.skipped;
    look.skipped = lab.skipped;
    look.wait = look.wait.saturating_sub(1);
    let fresh = look.build != Some(lab.build);
    if !fresh && !now && look.wait > 0 {
        return;
    }
    look.wait = EVERY;
    // The ground keeps its shape for as long as a bench stands: only its colours change.
    if !fresh && let Some(mut mesh) = look.mesh.as_ref().and_then(|(_, h)| meshes.get_mut(h)) {
        mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, colours(&lab, look.overlay, &look.shade));
        return;
    }
    let (positions, shade, indices) = relief(&lab);
    let colours = colours(&lab, look.overlay, &shade);
    look.shade = shade;
    if let Some((entity, handle)) = look.mesh.take() {
        commands.entity(entity).despawn();
        meshes.remove(&handle);
    }
    let material = look
        .material
        .get_or_insert_with(|| {
            materials.add(StandardMaterial {
                base_color: Color::WHITE,
                unlit: true,
                cull_mode: None,
                double_sided: true,
                ..default()
            })
        })
        .clone();
    let mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colours)
        .with_inserted_indices(Indices::U32(indices));
    let handle = meshes.add(mesh);
    let entity = commands.spawn((Mesh3d(handle.clone()), MeshMaterial3d(material), Placed::at(DVec3::ZERO))).id();
    look.mesh = Some((entity, handle));
    look.build = Some(lab.build);
}
