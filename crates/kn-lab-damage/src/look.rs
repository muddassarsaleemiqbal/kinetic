//! How the scene's bodies are drawn: each from the very shape the solver collides and weighs, coloured by its
//! material, one mesh and one material per kind shared by every body of that kind (so Bevy instances them), and
//! moved to where the solver has it every frame; a body taken out of the world is hidden.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{BodyId, Material, Pose, Shape};
use kn_shell::camera::Flyer;
use kn_shell::draw::{flat_mesh, shape_mesh};

use crate::sim::Lab;

/// The largest body framed when a scene opens, m³: the grounds and roads are left out.
const FRAMED: f64 = 2000.0;

/// The least the camera frames, m.
const NEAREST: f32 = 3.0;

/// A drawn body.
#[derive(Component)]
pub(crate) struct Drawn {
    body: BodyId,
    /// Its dented surface as last drawn; empty for a body drawn from its shape.
    skin: Vec<[DVec3; 3]>,
}

/// A loose part, by its place in the bench's list.
#[derive(Component)]
pub(crate) struct Part(usize);

/// Everything the lab has drawn of its bench.
pub(crate) type Shown = Or<(With<Drawn>, With<Part>)>;

/// Meshes and materials made so far.
#[derive(Resource, Default)]
pub(crate) struct Looks {
    meshes: Vec<(Shape, Handle<Mesh>)>,
    materials: Vec<([u8; 3], Handle<StandardMaterial>)>,
    /// The last body drawn: any after it came into the world since.
    last: Option<BodyId>,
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

/// Frames a scene just built: the camera back and above the box its bodies and
/// loose parts span (the grounds and roads left out), looking at its middle.
pub(crate) fn frame(mut lab: ResMut<Lab>, mut looks: ResMut<Looks>, mut camera: Query<(&mut Flyer, &mut Transform)>) {
    if lab.drawn {
        return;
    }
    let world = lab.rig.world();
    let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
    let small = world.bodies().filter(|&b| world.shape(b).is_some_and(|s| s.volume().value() < FRAMED));
    let small = small.filter_map(|b| world.pose(b));
    for pose in small.chain(lab.rig.parts().into_iter().map(|(_, pose)| pose)) {
        let p = pose.position.as_vec3();
        (lo, hi) = (lo.min(p), hi.max(p));
    }
    if lo.x <= hi.x
        && let Ok((mut flyer, mut t)) = camera.single_mut()
    {
        let (middle, size) = ((lo + hi) * 0.5, (hi - lo).max_element().max(NEAREST));
        flyer.aim(&mut t, middle + Vec3::new(0.0, 0.5 * size, 0.9 * size), middle);
    }
    looks.last = None;
    lab.drawn = true;
}

/// Draws the bodies that came into the world since the last frame, all of them on a bench's first.
pub(crate) fn add(
    mut commands: Commands,
    lab: Res<Lab>,
    mut looks: ResMut<Looks>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    if !lab.drawn {
        return;
    }
    let (world, last) = (lab.rig.world(), looks.last);
    for body in world.bodies().filter(|&b| last.is_none_or(|l| b > l)) {
        looks.last = Some(body);
        let (Some(shape), Some(material), Some(pose)) = (world.shape(body), world.material(body), world.pose(body))
        else {
            continue;
        };
        commands.spawn((
            Drawn { body, skin: Vec::new() },
            Mesh3d(looks.mesh(&mut meshes, shape)),
            MeshMaterial3d(looks.material(&mut materials, &material)),
            transform(&pose),
        ));
    }
}

/// Moves every drawn body to where the solver has it, draws a dented one's face afresh as it changes, and hides one the
/// world no longer holds.
pub(crate) fn sync(
    lab: Res<Lab>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut drawn: Query<(&mut Drawn, &mut Mesh3d, &mut Transform, &mut Visibility)>,
) {
    let world = lab.rig.world();
    for (mut d, mut mesh, mut t, mut v) in &mut drawn {
        match world.pose(d.body) {
            Some(p) => *t = transform(&p),
            None => *v = Visibility::Hidden,
        }
        if let Some(skin) = world.skin(d.body) {
            let surface = skin.surface();
            if surface != d.skin {
                let corners = surface.iter().flatten().map(|p| p.as_vec3().to_array()).collect();
                let count = u32::try_from(3 * surface.len()).unwrap_or(0);
                mesh.0 = meshes.add(flat_mesh(corners, (0..count).collect()));
                d.skin = surface;
            }
        }
    }
}

/// Draws the bench's loose parts where they are now, as unit cubes stretched to their sizes: more spawned as members
/// kink in two, and any past the list's end hidden.
pub(crate) fn parts(
    mut commands: Commands,
    lab: Res<Lab>,
    mut looks: ResMut<Looks>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut drawn: Query<(&Part, &mut Transform, &mut Visibility)>,
) {
    if !lab.drawn {
        return;
    }
    let boxes = lab.rig.parts();
    let place = |(size, pose): &(DVec3, Pose)| transform(pose).with_scale(size.as_vec3());
    let mut held = 0;
    for (part, mut t, mut v) in &mut drawn {
        held = held.max(part.0 + 1);
        if let Some(b) = boxes.get(part.0) {
            (*t, *v) = (place(b), Visibility::Inherited);
        } else {
            *v = Visibility::Hidden;
        }
    }
    for (i, b) in boxes.iter().enumerate().skip(held) {
        let cube = looks.mesh(&mut meshes, Shape::cuboid(DVec3::ONE));
        let paint = looks.material(&mut materials, &Material::ALUMINIUM);
        commands.spawn((Part(i), Mesh3d(cube), MeshMaterial3d(paint), place(b)));
    }
}
