//! The ground a scene's machines work, as a height field read from the terrain's own surface (solid and loose) round
//! them, made again every half second as they press and cut it, coloured by the soil at its top.

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::camera::Flyer;
use kn_shell::draw::f32_of;
use kn_shell::{Cast, Placed};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CELL, CellPos, World as Soil};
use kn_units::Meters;

use crate::look::Thing;
use crate::palette;
use crate::sim::{Lab, View};

/// Time between two height fields, s.
const EVERY: f64 = 0.5;
/// Quads along each side of the field, and the most it covers, m.
const QUADS: u32 = 160;
const MOST: f64 = 160.0;
/// The margin round the machines, and the least it covers, m.
const MARGIN: f64 = 8.0;
const LEAST: f64 = 32.0;

/// When the ground was last made, s.
#[derive(Resource, Default)]
pub(crate) struct GroundLook {
    made: f64,
}

/// The soil at the top of `cell`: the loose kind with the most lying on it, or the bank's at the depth it is cut to;
/// `None` on bedrock.
fn top_soil(ground: &Soil, cell: CellPos) -> Option<SoilKind> {
    let loose = ground.loose_ticks(cell);
    let most = SoilKind::ALL.iter().zip(loose).filter(|(_, t)| *t > 0).max_by_key(|(_, t)| *t);
    if let Some((kind, _)) = most {
        return Some(*kind);
    }
    let cut = (ground.original_units(cell) - ground.solid_units(cell)).max(0);
    ground.strata(cell).and_then(|s| s.kind_at(cut))
}

/// The square drawn round the bodies at `places` (x, z): its west and north edges and a quad's side, m. Where they
/// spread past [`MOST`], round `focus`.
pub(crate) fn square(places: &[[f64; 2]], focus: [f64; 2]) -> (f64, f64, f64) {
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in places {
        for ((l, h), x) in lo.iter_mut().zip(&mut hi).zip(p) {
            (*l, *h) = (l.min(*x), h.max(*x));
        }
    }
    let ([x0, z0], [x1, z1]) = (lo, hi);
    let side = (x1 - x0).max(z1 - z0) + 2.0 * MARGIN;
    let ([x, z], side) =
        if side <= MOST { ([0.5 * (x0 + x1), 0.5 * (z0 + z1)], side.max(LEAST)) } else { (focus, MOST) };
    let quad = CELL.value() * libm::ceil(side / f64::from(QUADS) / CELL.value());
    let whole = quad * f64::from(QUADS);
    (x - 0.5 * whole, z - 0.5 * whole, quad)
}

/// A view's height field round `focus`, its points from its north-west corner, and where that is.
fn field(view: &View<'_>, ground: &Soil, focus: [f64; 2]) -> (Placed, Mesh) {
    let world = view.world;
    let places: Vec<[f64; 2]> = world
        .bodies()
        .filter(|b| world.shape(*b).is_some_and(|s| s.volume().value() < 1e5))
        .filter_map(|b| world.pose(b).map(|p| [p.position.x, p.position.z]))
        .collect();
    let (west, north, quad) = square(&places, focus);
    let n = QUADS + 1;
    let (mut positions, mut colours) = (Vec::new(), Vec::new());
    for i in 0..n {
        for j in 0..n {
            let (x, z) = (west + quad * f64::from(j), north + quad * f64::from(i));
            let cell = CellPos::under(Meters::new(x), Meters::new(z));
            positions.push([x - west, ground.surface(cell), z - north].map(f32_of));
            colours.push(palette::vertex(top_soil(ground, cell).map_or(palette::ROCK, palette::soil)));
        }
    }
    let mut indices = Vec::new();
    for i in 0..QUADS {
        for j in 0..QUADS {
            let (a, b) = (i * n + j, (i + 1) * n + j);
            indices.extend([a, b, a + 1, a + 1, b, b + 1]);
        }
    }
    let mut mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colours)
        .with_inserted_indices(Indices::U32(indices));
    mesh.duplicate_vertices();
    mesh.compute_flat_normals();
    (Placed::at(view.aside + DVec3::new(west, 0.0, north)), mesh)
}

/// Makes the ground again every half second, or at once when the bench was built again.
pub(crate) fn draw(
    time: Res<Time<Real>>,
    lab: Res<Lab>,
    mut look: ResMut<GroundLook>,
    mut cast: Cast<Thing>,
    camera: Query<&Flyer>,
) {
    let views = lab.rig.views();
    let now = time.elapsed_secs_f64();
    if !lab.drawn || (now - look.made < EVERY && cast.has(Thing::Ground(0))) {
        return;
    }
    let eye = camera.single().map_or(DVec3::ZERO, |f| f.eye);
    let focus = lab.rig.subject().unwrap_or(eye);
    for (n, view) in views.iter().enumerate() {
        let Some(ground) = view.soil else { continue };
        look.made = now;
        let (place, mesh) = field(view, ground, [focus.x, focus.z]);
        cast.lay(Thing::Ground(n), place, mesh, |wardrobe| {
            wardrobe.materials.add(StandardMaterial {
                base_color: Color::WHITE,
                perceptual_roughness: 0.95,
                ..default()
            })
        });
    }
}
