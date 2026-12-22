//! How a scene's bodies are drawn: each from the very shape the solver collides and weighs, coloured by its material,
//! moved to where the solver has it every beat ([`Cast`]); the light; and the camera, carried with the scene's first machine while `F` holds it.

use bevy::camera::Exposure;
use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{BodyId, Material, Pose, Shape};
use kn_shell::camera::Flyer;
use kn_shell::draw::f32_of;
use kn_shell::{Cast, Dress, Paint, Placed};
use kn_stress::traction::train::profile::RADIUS;

use crate::palette;
use crate::props;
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

/// Something laid once for a bench and cleared with it.
#[derive(Component)]
pub(crate) struct Laid;

/// What a bench draws that moves or changes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum Thing {
    /// A body of one of its worlds.
    Body(usize, BodyId),
    /// One of the bench's props, by its place in their list.
    Piece(usize),
    /// The ground of one of its worlds.
    Ground(usize),
}

/// What something is dressed by.
enum What<'a> {
    Body(Option<Round>, Shape, Material),
    Prop(&'a props::Prop),
}

/// A matt paint.
pub(crate) const fn matt(rgb: [u8; 3]) -> Paint {
    Paint { rgb, metal: false }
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

/// Frames a bench just built.
pub(crate) fn frame(mut lab: ResMut<Lab>, mut follow: ResMut<Follow>, mut camera: Query<&mut Flyer>) {
    if let Ok(mut flyer) = camera.single_mut() {
        if let Rig::Tyre(rig) = &lab.rig {
            let r = rig.wheel().size[0];
            flyer.aim(DVec3::new(3.0 + r, 1.0 + 2.0 * r, 2.2 + 3.0 * r), DVec3::new(0.0, r, 0.0));
        } else if let Some(p) = lab.rig.subject() {
            let from = match lab.rig {
                Rig::Cars(_) | Rig::Crawl(_) => BESIDE,
                _ if alone(&lab.rig.round()) => NEAR,
                _ => FRAME,
            };
            flyer.aim(p + from, p);
        }
    }
    follow.last = None;
    lab.drawn = true;
}

/// Whether the bench is one wheelset by itself: it is seen without the load on its boxes, which would hide it.
fn alone(round: &[(BodyId, Round)]) -> bool {
    matches!(round, [(_, Round::Wheelset)])
}

/// Draws the bench's bodies and props where it has them.
pub(crate) fn show(lab: Res<Lab>, mut cast: Cast<Thing>) {
    let round = lab.rig.round();
    // A lone wheelset is seen without the load on its boxes, and a bench's crawler without the box round its tracks
    // (`props::tracks` draws its hull): they would hide them. Bench 1's wheel is drawn whole by its props.
    let bare = alone(&round) || matches!(lab.rig, Rig::Crawl(_) | Rig::Tyre(_));
    let props = props::props(&lab.rig);
    let views = lab.rig.views();
    let bodies = views.iter().enumerate().flat_map(|(n, view)| {
        let round = &round;
        view.world.bodies().filter_map(move |body| {
            let (shape, material) = (view.world.shape(body)?, view.world.material(body)?);
            let kind = round.iter().find(|(b, _)| *b == body).map(|(_, kind)| *kind);
            if shape.volume().value() > DRAWN || (bare && kind.is_none()) {
                return None;
            }
            let place = place(&view.world.pose(body)?, view.aside);
            Some((Thing::Body(n, body), place, What::Body(kind, shape, material)))
        })
    });
    let pieces = props.iter().enumerate().map(|(n, p)| (Thing::Piece(n), p.place, What::Prop(p)));
    cast.show(bodies.chain(pieces), |what, wardrobe| {
        let (kind, shape, material) = match what {
            What::Prop(prop) => return Some(prop.dress(wardrobe)),
            What::Body(kind, shape, material) => (kind, shape, material),
        };
        let made = match kind {
            None => return Some(wardrobe.plain(shape, matt(palette::body(material.density.value())))),
            Some(Round::Wheelset) => (wheelset_mesh(), WHEELS),
            Some(Round::Tyre(size)) => (tyre_mesh(size.map(f32_of)), RUBBER),
        };
        let (mesh, rgb) = made;
        Some(Dress { mesh: wardrobe.meshes.add(mesh), ..wardrobe.plain(shape, matt(rgb)) })
    });
    for (n, p) in props.iter().enumerate() {
        cast.paint(Thing::Piece(n), matt(p.rgb));
    }
}

/// `F` holds the camera to the scene's first machine or lets it go.
pub(crate) fn hold(keys: Res<ButtonInput<KeyCode>>, mut follow: ResMut<Follow>) {
    if keys.just_pressed(KeyCode::KeyF) {
        follow.on = !follow.on;
    }
}

/// Held, the camera is carried as far as the machine moved in the beat, so the machine stays where it was in the view.
pub(crate) fn carry(lab: Res<Lab>, mut follow: ResMut<Follow>, mut camera: Query<&mut Flyer>) {
    let now = lab.rig.subject();
    if follow.on
        && let (Some(from), Some(to), Ok(mut flyer)) = (follow.last, now, camera.single_mut())
    {
        flyer.carry(to - from);
    }
    follow.last = now;
}
