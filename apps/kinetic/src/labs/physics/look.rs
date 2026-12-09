//! How a body is drawn: a mesh made from the very shape the solver collides and weighs, coloured by its material.

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use kn_physics::{BodyId, Material, Shape};

use super::gears::GearSpec;

/// What a body looks like beyond its shape.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Look {
    /// Its shape, plainly.
    Plain,
    /// A spur gear: the teeth drawn from the same ISO parameters that size its body.
    Gear(GearSpec),
    /// A drum with a stripe across its face, so its turning shows.
    Striped,
    /// Its shape, painted this colour (a machine's housing).
    Painted([u8; 3]),
}

/// A body waiting to be drawn.
#[derive(Clone, Copy, Debug)]
pub(super) struct Visual {
    /// The body.
    pub(super) body: BodyId,
    /// Its shape.
    pub(super) shape: Shape,
    /// Its material, for its colour.
    pub(super) material: Material,
    /// How it is drawn.
    pub(super) look: Look,
}

/// Meshes and materials made so far, shared by every body that looks the same.
#[derive(Resource, Default)]
pub(crate) struct Looks {
    meshes: Vec<((Shape, Look), Handle<Mesh>)>,
    materials: Vec<([u8; 3], Handle<StandardMaterial>)>,
    marks: Vec<(GearSpec, Handle<Mesh>)>,
    white: Option<Handle<StandardMaterial>>,
}

impl Looks {
    /// The mesh for a shape drawn a given way.
    pub(super) fn mesh(&mut self, meshes: &mut Assets<Mesh>, shape: Shape, look: Look) -> Handle<Mesh> {
        if let Some((_, h)) = self.meshes.iter().find(|(k, _)| *k == (shape, look)) {
            return h.clone();
        }
        let mesh = match look {
            Look::Gear(spec) => super::gears::mesh(&spec),
            Look::Striped => striped_drum(shape),
            Look::Plain | Look::Painted(_) => plain(shape),
        };
        let handle = meshes.add(mesh);
        self.meshes.push(((shape, look), handle.clone()));
        handle
    }

    /// A gear's tooth-0 mark and its white paint.
    pub(super) fn mark(
        &mut self,
        meshes: &mut Assets<Mesh>,
        materials: &mut Assets<StandardMaterial>,
        spec: &GearSpec,
    ) -> (Handle<Mesh>, Handle<StandardMaterial>) {
        let mesh = match self.marks.iter().find(|(k, _)| k == spec) {
            Some((_, h)) => h.clone(),
            None => {
                let h = meshes.add(super::gears::mark(spec));
                self.marks.push((*spec, h.clone()));
                h
            }
        };
        let white = self
            .white
            .get_or_insert_with(|| {
                materials.add(StandardMaterial { base_color: Color::WHITE, unlit: true, ..default() })
            })
            .clone();
        (mesh, white)
    }

    /// The material for a body: its material's colour, tinted for a gear's pinion so the meshing reads.
    pub(super) fn material(
        &mut self,
        materials: &mut Assets<StandardMaterial>,
        visual: &Visual,
    ) -> Handle<StandardMaterial> {
        let rgb = colour(&visual.material, visual.look);
        if let Some((_, h)) = self.materials.iter().find(|(k, _)| *k == rgb) {
            return h.clone();
        }
        let [r, g, b] = rgb.map(|c| f32::from(c) / 255.0);
        let metal = visual.material.density.value() > 2500.0 && !matches!(visual.look, Look::Painted(_));
        let handle = materials.add(StandardMaterial {
            base_color: Color::srgb(r, g, b),
            perceptual_roughness: if metal { 0.45 } else { 0.85 },
            metallic: if metal { 0.6 } else { 0.0 },
            ..default()
        });
        self.materials.push((rgb, handle.clone()));
        handle
    }
}

/// A metre value as the renderer's single precision. Drawing only; the solver stays in f64.
#[expect(clippy::as_conversions, reason = "f64 to f32 for drawing has no lossless conversion; precision loss is fine")]
pub(super) fn f32_of(x: f64) -> f32 {
    x as f32
}

/// A material's colour, by what it is.
fn colour(material: &Material, look: Look) -> [u8; 3] {
    let d = material.density.value();
    let base = if d > 7000.0 {
        [150, 158, 170]
    } else if d > 2500.0 {
        [190, 196, 204]
    } else if d > 2000.0 {
        [160, 156, 148]
    } else if d > 800.0 {
        [40, 40, 44]
    } else {
        [176, 128, 78]
    };
    match look {
        Look::Gear(spec) if spec.teeth < 30 => [200, 150, 60],
        Look::Gear(_) => [214, 218, 224],
        Look::Striped => [120, 60, 50],
        Look::Painted(rgb) => rgb,
        _ => base,
    }
}

/// A shape's own mesh. Bevy's capsule and cylinder stand along y; the solver's lie along x.
fn plain(shape: Shape) -> Mesh {
    let lie = Quat::from_rotation_z(-core::f32::consts::FRAC_PI_2);
    match shape {
        Shape::Box { half_extents } => Cuboid::from_size(half_extents.as_vec3() * 2.0).mesh().build(),
        Shape::Sphere { radius } => Sphere::new(f32_of(radius.value())).mesh().uv(32, 18),
        Shape::Capsule { half_length, radius } => {
            Capsule3d::new(f32_of(radius.value()), f32_of(2.0 * half_length.value())).mesh().build().rotated_by(lie)
        }
        Shape::Cylinder { half_length, radius } => {
            Cylinder::new(f32_of(radius.value()), f32_of(2.0 * half_length.value()))
                .mesh()
                .resolution(48)
                .build()
                .rotated_by(lie)
        }
    }
}

/// A cylinder (along x) with a raised stripe across one face.
fn striped_drum(shape: Shape) -> Mesh {
    let mut mesh = plain(shape);
    let Shape::Cylinder { half_length, radius } = shape else { return mesh };
    let (h, r) = (f32_of(half_length.value()), f32_of(radius.value()));
    let stripe = Cuboid::new(0.02, 0.9 * r, 0.12 * r).mesh().build().translated_by(Vec3::new(h + 0.01, 0.45 * r, 0.0));
    if mesh.merge(&stripe).is_err() {
        return plain(shape);
    }
    mesh
}

/// A triangle mesh from positions alone, with flat normals.
pub(super) fn flat_mesh(positions: Vec<[f32; 3]>, triangles: Vec<u32>) -> Mesh {
    let mut mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_indices(Indices::U32(triangles));
    mesh.duplicate_vertices();
    mesh.compute_flat_normals();
    mesh
}
