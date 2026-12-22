//! The ground as a height field read from the terrain's own surface (solid and loose, `World::surface`) over the
//! square round the bench's bodies and the ground it has made (`extent`), made again every half second as the
//! machines press and cut it; coloured by the soil at its top, its wetness, its height or the pressure it remembers
//! (`V`).

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::draw::f32_of;
use kn_shell::{Cast, Placed};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CellPos, World as Ground};
use kn_units::Meters;

use crate::extent::{self, QUADS};
use crate::look::Thing;
use crate::palette;
use crate::sim::Lab;

/// Time between two height fields, s.
const EVERY: f64 = 0.5;

/// What the ground is coloured by.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Shade {
    /// The soil at its top: the loose soil lying on it, or the bank's layer at the depth it has been cut to.
    #[default]
    Soil,
    /// Its wetness, dry tan through slate to saturated deep blue.
    Wetness,
    /// Its height over the square, low dark to high light.
    Height,
    /// The greatest pressure it remembers, pale where nothing has pressed it.
    Pressed,
}

impl Shade {
    const fn next(self) -> Self {
        match self {
            Self::Soil => Self::Wetness,
            Self::Wetness => Self::Height,
            Self::Height => Self::Pressed,
            Self::Pressed => Self::Soil,
        }
    }

    /// Its name, for the panel.
    pub(crate) const fn name(self) -> &'static str {
        match self {
            Self::Soil => "soil",
            Self::Wetness => "wetness",
            Self::Height => "height",
            Self::Pressed => "the pressure it remembers",
        }
    }
}

/// The ground's look: its shading, the point it is drawn round, and when it was last made.
#[derive(Resource, Default)]
pub(crate) struct GroundLook {
    pub(crate) shade: Shade,
    /// The point the ground is drawn round where the bench spans more than is drawn: the machine the camera follows,
    /// or the ground the camera looks at (`follow::carry`).
    pub(crate) focus: [f64; 2],
    /// `V` was pressed since.
    turned: bool,
    /// When it was made, s.
    made: f64,
}

/// The soil at the top of `cell`: the loose kind with the most ticks lying on it, or the bank's layer at the depth
/// it has been cut to; `None` on bedrock.
pub(crate) fn top_soil(ground: &Ground, cell: CellPos) -> Option<SoilKind> {
    let loose = ground.loose_ticks(cell);
    let most = SoilKind::ALL.iter().zip(loose).filter(|(_, t)| *t > 0).max_by_key(|(_, t)| *t);
    if let Some((kind, _)) = most {
        return Some(*kind);
    }
    ground.kind_at(cell, ground.solid_units(cell))
}

/// The height field over the square, shaded by `shade`; round `focus` where what the bench shows is wider than the
/// most drawn; its points from its north-west corner, where it is placed.
fn field(lab: &Lab, shade: Shade, focus: [f64; 2]) -> (Placed, Mesh) {
    let ground = lab.site.terrain().world();
    let (west, north, quad) = extent::square(extent::shown(&lab.site), focus);
    let n = QUADS + 1;
    let mut cells = Vec::new();
    for i in 0..n {
        for j in 0..n {
            let (x, z) = (west + quad * f64::from(j), north + quad * f64::from(i));
            let cell = CellPos::under(Meters::new(x), Meters::new(z));
            cells.push((x, z, cell, ground.surface(cell)));
        }
    }
    let (low, high) = cells.iter().fold((f64::MAX, f64::MIN), |(l, h), c| (l.min(c.3), h.max(c.3)));
    let span = (high - low).max(1e-3);
    let positions: Vec<[f32; 3]> =
        cells.iter().map(|&(x, z, _, y)| [f32_of(x - west), f32_of(y), f32_of(z - north)]).collect();
    let colours: Vec<[f32; 4]> = cells
        .iter()
        .map(|&(_, _, cell, y)| {
            palette::vertex(match shade {
                Shade::Soil => top_soil(ground, cell).map_or(palette::ROCK, palette::soil),
                Shade::Wetness => palette::wetness(ground.moisture(cell)),
                Shade::Height => palette::height(f32_of((y - low) / span)),
                Shade::Pressed => palette::pressed(ground.preconsolidation(cell).value()),
            })
        })
        .collect();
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
    (Placed::at(DVec3::new(west, 0.0, north)), mesh)
}

/// Makes the ground again every half second, or at once when the bench was built again or `V` changed its shading;
/// where the bench spans more than is drawn (T5's vehicles, kilometres apart), round the machine the camera follows,
/// or else the ground ahead of the camera.
pub(crate) fn draw(time: Res<Time<Real>>, lab: Res<Lab>, mut look: ResMut<GroundLook>, mut cast: Cast<Thing>) {
    let due = time.elapsed_secs_f64() - look.made >= EVERY;
    if !lab.drawn || !(due || look.turned || !cast.has(Thing::Ground)) {
        return;
    }
    (look.made, look.turned) = (time.elapsed_secs_f64(), false);
    let (place, mesh) = field(&lab, look.shade, look.focus);
    cast.lay(Thing::Ground, place, mesh, |wardrobe| {
        wardrobe.materials.add(StandardMaterial { base_color: Color::WHITE, perceptual_roughness: 0.95, ..default() })
    });
}

/// `V` changes the shading.
pub(crate) fn shade(keys: Res<ButtonInput<KeyCode>>, mut look: ResMut<GroundLook>) {
    if keys.just_pressed(KeyCode::KeyV) {
        look.shade = look.shade.next();
        look.turned = true;
    }
}
