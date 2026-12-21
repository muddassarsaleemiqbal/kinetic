//! How the scene's bodies are drawn: each from the very shape the solver collides and weighs, coloured by its
//! material, one mesh and one material per kind shared by every body of that kind (so Bevy instances them), and
//! moved to where the solver has it every frame; a body taken out of the world is hidden.

use bevy::prelude::*;
use kn_physics::{BodyId, Material, Pose, Shape};
use kn_shell::camera::Flyer;
use kn_shell::draw::shape_mesh;

use crate::sim::{LabRes, Overlay};

/// The largest body framed when a scene opens, m³: the grounds and roads are left out.
const FRAMED: f64 = 2000.0;

/// A drawn body.
#[derive(Component)]
pub(crate) struct Drawn(BodyId);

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

/// A material's colour, by its density: steel, aluminium, concrete, rubber, wood; a person's clothed limbs and boots
/// (rubber's density) in a work jacket's orange.
fn colour(material: &Material) -> [u8; 3] {
    let d = material.density.value();
    if (d - 1100.0).abs() < 200.0 && material.friction <= 0.7 {
        return [226, 120, 40];
    }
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
/// grounds and roads left out), looking at its middle.
pub(crate) fn draw(
    mut commands: Commands,
    mut lab: ResMut<LabRes>,
    mut looks: ResMut<Looks>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut camera: Query<(&mut Flyer, &mut Transform)>,
) {
    let lab = &mut lab.0;
    if lab.drawn {
        return;
    }
    let world = lab.site.world();
    let bodies: Vec<(BodyId, Shape, Material, Pose)> =
        world.bodies().filter_map(|b| Some((b, world.shape(b)?, world.material(b)?, world.pose(b)?))).collect();
    let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
    for (_, shape, _, pose) in &bodies {
        if shape.volume().value() < FRAMED {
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
    for (body, shape, material, pose) in bodies {
        commands.spawn((
            Drawn(body),
            Mesh3d(looks.mesh(&mut meshes, shape)),
            MeshMaterial3d(looks.material(&mut materials, &material)),
            transform(&pose),
        ));
    }
    lab.drawn = true;
}

/// Moves every drawn body to where the solver has it, and hides one the world no longer holds.
pub(crate) fn sync(
    mut commands: Commands,
    mut lab: ResMut<LabRes>,
    mut looks: ResMut<Looks>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut drawn: Query<(&Drawn, &mut Transform, &mut Visibility)>,
) {
    let lab = &mut lab.0;
    let world = lab.site.world();
    // Bodies put in since the bench was drawn (a fallen worker's replacement, a crowd person promoted) are drawn too.
    let known = drawn.iter().map(|(d, ..)| d.0).max();
    for b in world.bodies().filter(|b| known.is_none_or(|k| *b > k)) {
        if let (Some(shape), Some(material), Some(pose)) = (world.shape(b), world.material(b), world.pose(b)) {
            commands.spawn((
                Drawn(b),
                Mesh3d(looks.mesh(&mut meshes, shape)),
                MeshMaterial3d(looks.material(&mut materials, &material)),
                transform(&pose),
            ));
        }
    }
    for (d, mut t, mut v) in &mut drawn {
        match world.pose(d.0) {
            Some(p) => *t = transform(&p),
            None => *v = Visibility::Hidden,
        }
    }
}

/// The overlay: on balance, each full body's centre of mass on the ground (a white ring) and its capture point
/// (`x + v / ω`, ω = √(g / h), a yellow ring) joined by a line; on reach, a line from each worker's shoulders to their
/// hands.
pub(crate) fn overlay(lab: Res<LabRes>, mut gizmos: Gizmos) {
    let lab = &lab.0;
    let world = lab.site.world();
    let people = lab
        .site
        .walkers()
        .map(|w| &w.person)
        .chain(lab.site.riders().map(|r| &r.person))
        .chain(lab.site.drivers().map(|d| &d.person))
        .chain(lab.site.climbers().map(|c| &c.person));
    for p in people {
        match lab.overlay {
            Overlay::Balance => {
                let (c, v) = p.centre_of_mass(world);
                let Some(feet) = p.ankles(world) else { continue };
                let h = (c.y - feet.y).max(0.3);
                let omega = kn_math::det::sqrt(9.806_65 / h);
                let ground = kn_math::DVec3::new(c.x, feet.y - 0.08, c.z);
                let capture = ground + kn_math::DVec3::new(v.x, 0.0, v.z) / omega;
                let flat = Isometry3d::new(Vec3::ZERO, Quat::from_rotation_x(core::f32::consts::FRAC_PI_2));
                let ring = |at: kn_math::DVec3| Isometry3d { translation: at.as_vec3().into(), ..flat };
                gizmos.circle(ring(ground), 0.05, Color::WHITE);
                gizmos.circle(ring(capture), 0.07, Color::srgb(1.0, 0.85, 0.1));
                gizmos.line(ground.as_vec3(), capture.as_vec3(), Color::srgb(1.0, 0.85, 0.1));
            }
            Overlay::Reach => {
                use kn_person::body::{Joint, Segment};
                for (shoulder, hand) in
                    [(Joint::ShoulderLeft, Segment::HandLeft), (Joint::ShoulderRight, Segment::HandRight)]
                {
                    if let (Some(s), Some(h)) =
                        (p.anchor(world, shoulder), p.body(hand).and_then(|b| world.pose(b)).map(|q| q.position))
                    {
                        gizmos.line(s.as_vec3(), h.as_vec3(), Color::srgb(0.3, 0.9, 1.0));
                    }
                }
            }
            Overlay::Comfort => {}
        }
    }
}
