//! How a scene's bodies are drawn: each from the very shape the solver collides and weighs, coloured by its material,
//! one mesh and one material per kind shared by every body of that kind (so Bevy instances them), moved to where the
//! solver has it every frame; the light; and the camera, carried with the scene's first machine while `F` holds it.

use bevy::camera::Exposure;
use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{BodyId, Pose, Shape};
use kn_shell::Placed;
use kn_shell::camera::Flyer;
use kn_shell::draw::{f32_of, shape_mesh};
use kn_stress::traction::train::profile::RADIUS;

use crate::palette;
use crate::sim::{Lab, Rig, Round};

/// The largest body drawn, m³: grounds and roads are left out.
const DRAWN: f64 = 1e5;
/// How far a machine is framed from: back and up, m.
const FRAME: DVec3 = DVec3::new(4.0, 7.0, 16.0);
/// How far bench 5's lone wheelset is framed from, m.
const NEAR: DVec3 = DVec3::new(3.2, 1.6, 3.4);
/// How far bench 2's vehicle is framed from, m.
const BESIDE: DVec3 = DVec3::new(-7.0, 4.5, 9.0);
/// Worn wheel steel.
const WHEELS: [u8; 3] = [92, 88, 86];
/// A tyre's.
const RUBBER: [u8; 3] = [44, 44, 48];

/// A drawn thing, cleared with the bench: a body of one of its worlds, or something else.
#[derive(Component)]
pub(crate) struct Drawn(pub(crate) Option<(usize, BodyId)>);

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

    /// The matt material of colour `rgb`.
    pub(crate) fn material(
        &mut self,
        materials: &mut Assets<StandardMaterial>,
        rgb: [u8; 3],
    ) -> Handle<StandardMaterial> {
        if let Some((_, h)) = self.materials.iter().find(|(c, _)| *c == rgb) {
            return h.clone();
        }
        let [r, g, b] = rgb.map(|c| f32::from(c) / 255.0);
        let h = materials.add(StandardMaterial {
            base_color: Color::srgb(r, g, b),
            perceptual_roughness: 0.8,
            ..default()
        });
        self.materials.push((rgb, h.clone()));
        h
    }
}

/// The sun, the sky's fill light and a sky.
pub(crate) fn spawn_light(mut commands: Commands) {
    commands.insert_resource(ClearColor(Color::srgb(0.55, 0.68, 0.82)));
    commands.insert_resource(GlobalAmbientLight { brightness: palette::ambient(), ..default() });
    commands.spawn((
        DirectionalLight { illuminance: palette::SUN, shadow_maps_enabled: false, ..default() },
        Transform::from_translation(palette::SUN_FROM).looking_at(Vec3::ZERO, Vec3::Y),
    ));
}

/// Sets the camera's exposure for the sun, once it is spawned.
pub(crate) fn expose(mut commands: Commands, camera: Query<Entity, With<Flyer>>) {
    for entity in &camera {
        commands.entity(entity).insert(Exposure { ev100: palette::exposure() });
    }
}

/// Whether the camera is carried with the scene's first machine, and where that was when it last was.
#[derive(Resource)]
pub(crate) struct Follow {
    pub(crate) on: bool,
    last: Option<DVec3>,
}

impl Default for Follow {
    fn default() -> Self {
        Self { on: true, last: None }
    }
}

/// Where a body at `pose` is, its world laid `aside`.
fn place(pose: &Pose, aside: DVec3) -> Placed {
    Placed::at(pose.position + aside).turned(pose.rotation)
}

/// A wheelset's wheels on their axle, along its own `z`: each a tread of the rolling radius with its flange inside it,
/// and a bar across either face, so that its turning shows.
fn wheelset_mesh() -> Mesh {
    let lie = Quat::from_rotation_x(core::f32::consts::FRAC_PI_2);
    let drum = |radius: f32, wide: f32, at: f32| {
        Cylinder::new(radius, wide).mesh().resolution(40).build().rotated_by(lie).translated_by(Vec3::Z * at)
    };
    let (tread, flange) = (f32_of(RADIUS), f32_of(RADIUS) + 0.028);
    let mut mesh = drum(0.09, 1.5, 0.0);
    for side in [1.0, -1.0] {
        // S1002's 135 mm rim, its 33 mm flange on the inside, 1,360 mm back to back.
        let parts = [
            drum(tread, 0.102, side * (0.68 + 0.084)),
            drum(flange, 0.033, side * (0.68 + 0.0165)),
            Mesh::from(Cuboid::new(1.6 * tread, 0.1, 0.03)).translated_by(Vec3::Z * side * 0.83),
        ];
        for part in parts {
            // The same attributes in each: they always join.
            let _ = mesh.merge(&part);
        }
    }
    mesh
}

/// A tyre `radius` and `wide` on its rim, about its own `z`, a bar across either face so that its turning shows.
fn tyre_mesh([radius, wide]: [f32; 2]) -> Mesh {
    let lie = Quat::from_rotation_x(core::f32::consts::FRAC_PI_2);
    let mut mesh = Cylinder::new(radius, wide).mesh().resolution(40).build().rotated_by(lie);
    for side in [1.0, -1.0] {
        let bar = Cuboid::new(1.3 * radius, 0.2 * radius, 0.03);
        let _ = mesh.merge(&Mesh::from(bar).translated_by(Vec3::Z * side * 0.5 * wide));
    }
    mesh
}

/// Draws every body of a bench just built, and frames it.
pub(crate) fn draw(
    mut commands: Commands,
    mut lab: ResMut<Lab>,
    mut looks: ResMut<Looks>,
    mut follow: ResMut<Follow>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut camera: Query<&mut Flyer>,
) {
    if lab.drawn {
        return;
    }
    let round = lab.rig.round();
    let alone = matches!(round.as_slice(), [(_, Round::Wheelset)]);
    let mut wheels: Vec<(Round, Handle<Mesh>)> = Vec::new();
    for (n, view) in lab.rig.views().iter().enumerate() {
        let world = view.world;
        for body in world.bodies() {
            let (Some(shape), Some(material), Some(pose)) = (world.shape(body), world.material(body), world.pose(body))
            else {
                continue;
            };
            // A lone wheelset is seen without the load on its boxes, and a bench's crawler without the box round its
            // tracks (`props::tracks` draws its hull): they would hide them.
            let bare = alone || matches!(lab.rig, Rig::Crawl(_));
            if shape.volume().value() > DRAWN || (bare && !round.iter().any(|(b, _)| *b == body)) {
                continue;
            }
            let kind = round.iter().find(|(b, _)| *b == body).map(|(_, kind)| *kind);
            let (mesh, rgb) = match kind {
                None => (looks.mesh(&mut meshes, shape), palette::body(material.density.value())),
                Some(kind) => {
                    let made = wheels.iter().find(|(k, _)| *k == kind).map(|(_, h)| h.clone());
                    let mesh = made.unwrap_or_else(|| {
                        let h = meshes.add(match kind {
                            Round::Wheelset => wheelset_mesh(),
                            Round::Tyre(size) => tyre_mesh(size.map(f32_of)),
                        });
                        wheels.push((kind, h.clone()));
                        h
                    });
                    (mesh, if kind == Round::Wheelset { WHEELS } else { RUBBER })
                }
            };
            commands.spawn((
                Drawn(Some((n, body))),
                Mesh3d(mesh),
                MeshMaterial3d(looks.material(&mut materials, rgb)),
                place(&pose, view.aside),
            ));
        }
    }
    if let Ok(mut flyer) = camera.single_mut() {
        if let Rig::Tyre(rig) = &lab.rig {
            let r = rig.wheel().size[0];
            flyer.aim(DVec3::new(3.0 + r, 1.0 + 2.0 * r, 2.2 + 3.0 * r), DVec3::new(0.0, r, 0.0));
        } else if let Some(p) = lab.rig.subject() {
            let from = match lab.rig {
                Rig::Cars(_) | Rig::Crawl(_) => BESIDE,
                _ if alone => NEAR,
                _ => FRAME,
            };
            flyer.aim(p + from, p);
        }
    }
    follow.last = None;
    lab.drawn = true;
}

/// Moves every drawn body to where the solver has it.
pub(crate) fn sync(lab: Res<Lab>, mut drawn: Query<(&Drawn, &mut Placed)>) {
    let views = lab.rig.views();
    for (d, mut t) in &mut drawn {
        let Some((n, body)) = d.0 else { continue };
        if let Some(view) = views.get(n)
            && let Some(pose) = view.world.pose(body)
        {
            *t = place(&pose, view.aside);
        }
    }
}

/// `F` holds the camera to the scene's first machine or lets it go; held, it is carried as far as the machine moved
/// since the last frame, so the machine stays where it was in the view.
pub(crate) fn carry(
    keys: Res<ButtonInput<KeyCode>>,
    lab: Res<Lab>,
    mut follow: ResMut<Follow>,
    mut camera: Query<&mut Flyer>,
) {
    if keys.just_pressed(KeyCode::KeyF) {
        follow.on = !follow.on;
    }
    let now = lab.rig.subject();
    if follow.on
        && let (Some(from), Some(to), Ok(mut flyer)) = (follow.last, now, camera.single_mut())
    {
        flyer.eye += to - from;
    }
    follow.last = now;
}
