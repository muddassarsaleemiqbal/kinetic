//! How the scene's bodies are drawn: each from the very shape the solver collides and weighs, coloured by its
//! material, one mesh and one material per kind shared by every body of that kind (so Bevy instances them), and
//! moved to where the solver has it every frame.

use bevy::prelude::*;
use kn_physics::{BodyId, Material, Pose, Shape};
use kn_shell::camera::Flyer;
use kn_shell::draw::shape_mesh;

use crate::sim::Lab;

/// A drawn body.
#[derive(Component)]
pub(crate) struct Drawn {
    island: usize,
    body: BodyId,
}

/// Meshes and materials made so far.
#[derive(Resource, Default)]
pub(crate) struct Looks {
    meshes: Vec<(Shape, Handle<Mesh>)>,
    materials: Vec<([u8; 3], Handle<StandardMaterial>)>,
}

impl Looks {
    fn mesh(&mut self, meshes: &mut Assets<Mesh>, shape: Shape) -> Handle<Mesh> {
        if let Some((_, h)) = self.meshes.iter().find(|(s, _)| *s == shape) {
            return h.clone();
        }
        let h = meshes.add(shape_mesh(shape));
        self.meshes.push((shape, h.clone()));
        h
    }

    fn material(&mut self, materials: &mut Assets<StandardMaterial>, material: &Material) -> Handle<StandardMaterial> {
        let rgb = colour(material);
        if let Some((_, h)) = self.materials.iter().find(|(c, _)| *c == rgb) {
            return h.clone();
        }
        let [r, g, b] = rgb.map(|c| f32::from(c) / 255.0);
        let metal = material.density.value() > 2500.0;
        let h = materials.add(StandardMaterial {
            base_color: Color::srgb(r, g, b),
            perceptual_roughness: if metal { 0.45 } else { 0.85 },
            metallic: if metal { 0.6 } else { 0.0 },
            ..default()
        });
        self.materials.push((rgb, h.clone()));
        h
    }
}

/// A material's colour, by its density: steel, aluminium, concrete, rubber, wood.
fn colour(material: &Material) -> [u8; 3] {
    let d = material.density.value();
    if d > 7000.0 {
        [150, 158, 170]
    } else if d > 2500.0 {
        [190, 196, 204]
    } else if d > 2000.0 {
        [160, 156, 148]
    } else if d > 800.0 {
        [40, 40, 44]
    } else {
        [176, 128, 78]
    }
}

/// A pose as a transform.
fn transform(pose: &Pose) -> Transform {
    Transform::from_translation(pose.position.as_vec3()).with_rotation(pose.rotation.as_quat())
}

/// Draws every body of a scene just built, and frames it: the camera back and above the box its bodies span (the
/// ground and anything over 100 m left out), looking at its middle. The camera once opened inside the pile.
pub(crate) fn draw(
    mut commands: Commands,
    mut lab: ResMut<Lab>,
    mut looks: ResMut<Looks>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut camera: Query<(&mut Flyer, &mut Transform)>,
) {
    if lab.drawn {
        return;
    }
    let stages = lab.scene.stages();
    let mut bodies: Vec<(usize, BodyId, Shape, Material, Pose)> = Vec::new();
    for (island, stage) in stages.iter().enumerate() {
        let world = &stage.world;
        for b in world.bodies() {
            if let (Some(shape), Some(material), Some(pose)) = (world.shape(b), world.material(b), world.pose(b)) {
                // Skip duplicate ground slabs from later islands.
                if island > 0 && shape.volume().value() >= 1e6 {
                    continue;
                }
                bodies.push((island, b, shape, material, pose));
            }
        }
    }
    let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
    for (_, _, shape, _, pose) in &bodies {
        if shape.volume().value() < 1e6 {
            let p = pose.position.as_vec3();
            (lo, hi) = (lo.min(p), hi.max(p));
        }
    }
    if lo.x <= hi.x
        && let Ok((mut flyer, mut t)) = camera.single_mut()
    {
        let (middle, size) = ((lo + hi) * 0.5, (hi - lo).max_element().max(5.0));
        flyer.aim(&mut t, middle + Vec3::new(0.0, 0.5 * size, 0.9 * size), middle);
    }
    for (island, body, shape, material, pose) in bodies {
        commands.spawn((
            Drawn { island, body },
            Mesh3d(looks.mesh(&mut meshes, shape)),
            MeshMaterial3d(looks.material(&mut materials, &material)),
            transform(&pose),
        ));
    }
    lab.drawn = true;
}

/// Moves every drawn body to where the solver has it.
pub(crate) fn sync(lab: Res<Lab>, mut drawn: Query<(&Drawn, &mut Transform)>) {
    let stages = lab.scene.stages();
    for (d, mut t) in &mut drawn {
        if let Some(p) = stages.get(d.island).and_then(|s| s.world.pose(d.body)) {
            *t = transform(&p);
        }
    }
}
