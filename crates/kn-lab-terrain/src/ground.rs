//! The ground as a height field read from the terrain's own surface (solid and loose, `World::surface`) over the
//! square the bench's bodies span, made again every half second as the machines press and cut it; coloured by the
//! soil at its top, its wetness or its height (`V`); and the soil in flight as small cubes.

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use kn_shell::draw::f32_of;
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CELL, CellPos, World as Ground};
use kn_units::Meters;

use crate::look::Drawn;
use crate::sim::Lab;

/// Quads along each side of the height field.
const QUADS: u32 = 160;
/// Frames between two height fields: half a second at 60 fps.
const EVERY: u32 = 30;
/// The margin round the bodies' square, and its least and greatest side, m.
const MARGIN: f64 = 6.0;
const LEAST: f64 = 16.0;
const MOST: f64 = 256.0;
/// Parcels drawn at most.
const PARCELS: usize = 400;

/// What the ground is coloured by.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Shade {
    /// The soil at its top: the loose soil lying on it, or the bank's layer at the depth it has been cut to.
    #[default]
    Soil,
    /// Its wetness, dry tan to saturated blue.
    Wetness,
    /// Its height over the square, low dark to high light.
    Height,
}

impl Shade {
    const fn next(self) -> Self {
        match self {
            Self::Soil => Self::Wetness,
            Self::Wetness => Self::Height,
            Self::Height => Self::Soil,
        }
    }

    /// Its name, for the panel.
    pub(crate) const fn name(self) -> &'static str {
        match self {
            Self::Soil => "soil",
            Self::Wetness => "wetness",
            Self::Height => "height",
        }
    }
}

/// The ground's look: its shading, its material, the parcels' mesh and material, and the frames to the next field.
#[derive(Resource, Default)]
pub(crate) struct GroundLook {
    pub(crate) shade: Shade,
    material: Option<Handle<StandardMaterial>>,
    parcel: Option<(Handle<Mesh>, Handle<StandardMaterial>)>,
    wait: u32,
}

/// The drawn ground.
#[derive(Component)]
pub(crate) struct Field(Handle<Mesh>);

/// A drawn parcel.
#[derive(Component)]
pub(crate) struct Flying;

/// A soil's colour.
const fn soil_colour(kind: SoilKind) -> [f32; 3] {
    match kind {
        SoilKind::Sand => [0.86, 0.76, 0.52],
        SoilKind::Loam => [0.45, 0.33, 0.2],
        SoilKind::Clay => [0.62, 0.38, 0.26],
        SoilKind::Gravel => [0.6, 0.58, 0.55],
        SoilKind::Peat => [0.22, 0.16, 0.11],
        SoilKind::Silt => [0.66, 0.6, 0.48],
        SoilKind::Snow => [0.94, 0.95, 0.98],
        SoilKind::CrushedRock => [0.5, 0.5, 0.52],
    }
}

/// The bedrock's colour, where the soil has been cut away to it.
const ROCK: [f32; 3] = [0.36, 0.36, 0.38];

/// The soil at the top of `cell`: the loose kind with the most ticks lying on it, or the bank's layer at the depth
/// it has been cut to; `None` on bedrock.
fn top_soil(ground: &Ground, cell: CellPos) -> Option<SoilKind> {
    let loose = ground.loose_ticks(cell);
    let most = SoilKind::ALL.iter().zip(loose).filter(|(_, t)| *t > 0).max_by_key(|(_, t)| *t);
    if let Some((kind, _)) = most {
        return Some(*kind);
    }
    let cut = (ground.original_units(cell) - ground.solid_units(cell)).max(0);
    ground.strata(cell).and_then(|s| s.kind_at(cut))
}

/// The square to draw: its west and north edges, and its quad's side, all m; the bodies' square with a margin.
fn square(lab: &Lab) -> (f64, f64, f64) {
    let world = &lab.site.world;
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    for b in world.bodies() {
        let small = world.shape(b).is_some_and(|s| s.volume().value() < 1e6);
        if let (true, Some(pose)) = (small, world.pose(b)) {
            let p = pose.position;
            lo = [lo[0].min(p.x), lo[1].min(p.z)];
            hi = [hi[0].max(p.x), hi[1].max(p.z)];
        }
    }
    if lo[0] > hi[0] {
        (lo, hi) = ([0.0; 2], [0.0; 2]);
    }
    let side = (hi[0] - lo[0]).max(hi[1] - lo[1]) + 2.0 * MARGIN;
    let side = side.clamp(LEAST, MOST);
    let quad = CELL.value() * libm::ceil(side / f64::from(QUADS) / CELL.value());
    let whole = quad * f64::from(QUADS);
    let mid = [0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1])];
    (mid[0] - 0.5 * whole, mid[1] - 0.5 * whole, quad)
}

/// The height field over the square, shaded by `shade`.
fn field(lab: &Lab, shade: Shade) -> Mesh {
    let ground = lab.site.terrain().world();
    let (west, north, quad) = square(lab);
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
    let positions: Vec<[f32; 3]> = cells.iter().map(|&(x, z, _, y)| [f32_of(x), f32_of(y), f32_of(z)]).collect();
    let colours: Vec<[f32; 4]> = cells
        .iter()
        .map(|&(_, _, cell, y)| {
            let [r, g, b] = match shade {
                Shade::Soil => top_soil(ground, cell).map_or(ROCK, soil_colour),
                Shade::Wetness => {
                    let w = f32::from(ground.moisture(cell)) / 255.0;
                    [0.82 - 0.66 * w, 0.72 - 0.42 * w, 0.52 + 0.3 * w]
                }
                Shade::Height => {
                    let t = f32_of((y - low) / span);
                    [0.15 + 0.75 * t, 0.2 + 0.7 * t, 0.15 + 0.6 * t]
                }
            };
            [r, g, b, 1.0]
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
    mesh
}

/// Makes the ground again every half second, or at once when the bench was built again or `V` changed its shading.
pub(crate) fn draw(
    mut commands: Commands,
    keys: Res<ButtonInput<KeyCode>>,
    lab: Res<Lab>,
    mut look: ResMut<GroundLook>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    fields: Query<(Entity, &Field)>,
) {
    if !lab.drawn {
        return;
    }
    let mut now = fields.is_empty();
    if keys.just_pressed(KeyCode::KeyV) {
        look.shade = look.shade.next();
        now = true;
    }
    look.wait = look.wait.saturating_sub(1);
    if !now && look.wait > 0 {
        return;
    }
    look.wait = EVERY;
    for (entity, f) in &fields {
        commands.entity(entity).despawn();
        meshes.remove(&f.0);
    }
    let material = look
        .material
        .get_or_insert_with(|| {
            materials.add(StandardMaterial { base_color: Color::WHITE, perceptual_roughness: 0.95, ..default() })
        })
        .clone();
    let mesh = meshes.add(field(&lab, look.shade));
    commands.spawn((Drawn::other(), Field(mesh.clone()), Mesh3d(mesh), MeshMaterial3d(material)));
}

/// Draws the soil in flight, the first [`PARCELS`] parcels, as small cubes where they are.
pub(crate) fn parcels(
    mut commands: Commands,
    lab: Res<Lab>,
    mut look: ResMut<GroundLook>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    flying: Query<Entity, With<Flying>>,
) {
    for entity in &flying {
        commands.entity(entity).despawn();
    }
    if !lab.drawn {
        return;
    }
    let (mesh, material) = look
        .parcel
        .get_or_insert_with(|| {
            let [r, g, b] = soil_colour(SoilKind::Loam);
            (
                meshes.add(Cuboid::new(0.15, 0.15, 0.15)),
                materials.add(StandardMaterial { base_color: Color::srgb(r, g, b), ..default() }),
            )
        })
        .clone();
    for p in lab.site.terrain().world().parcels().iter().take(PARCELS) {
        let [x, y, z] = p.position.map(|m| f32_of(m.value()));
        commands.spawn((
            Drawn::other(),
            Flying,
            Mesh3d(mesh.clone()),
            MeshMaterial3d(material.clone()),
            Transform::from_xyz(x, y, z),
        ));
    }
}
