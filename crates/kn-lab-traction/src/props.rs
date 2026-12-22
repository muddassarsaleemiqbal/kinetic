//! What has no body of its own to draw: bench 3's tracks ([`tracks`]), and bench 1: the belt with its marks and its kerb, the wheel on its fork, and on the belt the friction ellipse
//! and the ground's force in it. Each is a unit box or cylinder stretched to its size ([`Prop`], a plain function of
//! the rig), so a frame only moves them; one with no size is not seen.

use bevy::prelude::*;
use kn_shell::Placed;
use kn_shell::draw::f32_of;
use kn_stress::traction::bench::flat::{FlatTrack, Ground};

use crate::look::{Drawn, Looks};
use crate::sim::{Lab, Rig};

mod tracks;

/// The belt's length and width, m, and a mark's.
const BELT: [f32; 2] = [4.0, 1.4];
const MARKS: u8 = 4;
/// Points round the ellipse.
const ROUND: u8 = 24;
/// An arrow's length for the wheel's whole load, m.
const ARROW: f32 = 1.0;
/// How far over the belt the arrows lie, m.
const LIFT: f32 = 0.012;

/// What a prop is made from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Form {
    /// A cube of side 1.
    Block,
    /// A cylinder of radius 1 and length 1 along z.
    Drum,
}

/// Something drawn that is no body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Prop {
    pub(crate) form: Form,
    pub(crate) rgb: [u8; 3],
    pub(crate) place: Transform,
}

/// A drawn prop, by its place in [`props`].
#[derive(Component)]
pub(crate) struct Piece(usize);

fn block(rgb: [u8; 3], size: Vec3, at: Vec3) -> Prop {
    Prop { form: Form::Block, rgb, place: Transform::from_translation(at).with_scale(size) }
}

/// The belt's colour under each ground.
const fn belt(ground: Ground) -> [u8; 3] {
    match ground {
        Ground::Dry | Ground::Kerb => [92, 92, 96],
        Ground::Wet => [52, 66, 84],
        Ground::Mud => [104, 72, 48],
    }
}

/// Bench 1's props. The wheel's heading is `+x` and its left `−z`.
fn tyre(rig: &FlatTrack) -> Vec<Prop> {
    let (w, r) = (rig.wheel(), rig.reading());
    let [length, width] = BELT;
    let mut out = vec![block(belt(rig.setting().1), Vec3::new(length, 0.1, width), Vec3::new(0.0, -0.05, 0.0))];
    let run = f32_of(w.belt);
    for k in 0..MARKS {
        let x = (f32::from(k) - run).rem_euclid(length) - 0.5 * length;
        out.push(block([206, 206, 196], Vec3::new(0.06, 0.006, width), Vec3::new(x, 0.0, 0.0)));
    }
    // The kerb, and the next one round the belt, cut off at the belt's ends.
    for next in [0.0, length] {
        let (rise, [from, to]) = rig.kerb_at().map_or((0.0, [0.0; 2]), |(h, e)| (f32_of(h), e.map(f32_of)));
        let ends = [from + next, to + next].map(|x| x.clamp(-0.5 * length, 0.5 * length));
        let [a, b] = ends;
        let size = Vec3::new((b - a).max(0.0), rise, width);
        out.push(block(
            [168, 164, 154],
            if size.x > 0.0 { size } else { Vec3::ZERO },
            Vec3::new(0.5 * (a + b), 0.5 * rise, 0.0),
        ));
    }
    let [free, wide, rim] = w.size.map(f32_of);
    let centre = Vec3::new(0.0, f32_of(w.height), 0.0);
    let steer = Quat::from_rotation_y(f32_of(w.steer));
    let turned = steer * Quat::from_rotation_z(-f32_of(w.rolled));
    let drum = |rgb, radius: f32, wide: f32| Prop {
        form: Form::Drum,
        rgb,
        place: Transform { translation: centre, rotation: turned, scale: Vec3::new(radius, radius, wide) },
    };
    let rubber = if r.unseated { [150, 40, 34] } else { [38, 38, 42] };
    out.push(drum(rubber, free, wide));
    out.push(drum([188, 192, 200], rim, wide * 1.02));
    // A spoke, so its turning shows, and the fork that holds it.
    out.push(Prop {
        form: Form::Block,
        rgb: [70, 72, 78],
        place: Transform {
            translation: centre,
            rotation: turned,
            scale: Vec3::new(1.8 * rim, 0.12 * rim, wide * 1.05),
        },
    });
    for side in [-1.0, 1.0] {
        let arm = centre + steer * Vec3::new(0.0, 0.7 * free, side * (0.5 * wide + 0.06));
        let size = Vec3::new(0.08, 1.4 * free + 0.1, 0.05);
        out.push(Prop {
            form: Form::Block,
            rgb: [214, 168, 46],
            place: Transform { translation: arm, rotation: steer, scale: size },
        });
    }
    force(&mut out, (r.force, r.most, r.load), steer);
    out
}

/// Everything drawn for `rig` beside its bodies, always as many and in the same order.
pub(crate) fn props(rig: &Rig) -> Vec<Prop> {
    match rig {
        Rig::Tyre(rig) => tyre(rig),
        Rig::Crawl(rig) => tracks::props(rig),
        _ => Vec::new(),
    }
}

/// The friction ellipse as a ring of points on the belt round the contact, and the force along and across in it.
fn force(out: &mut Vec<Prop>, (force, most, load): ([f64; 2], [f64; 2], f64), steer: Quat) {
    let share = |f: f64| if load > 0.0 { f32_of(f / load) * ARROW } else { 0.0 };
    let ([fx, fy], [mx, my]) = (force.map(share), most.map(share));
    let on = |x: f32, y: f32| steer * Vec3::new(x, 0.0, -y) + Vec3::Y * LIFT;
    for k in 0..ROUND {
        let a = core::f32::consts::TAU * f32::from(k) / f32::from(ROUND);
        out.push(block([240, 240, 236], Vec3::splat(0.025), on(mx * libm::cosf(a), my * libm::sinf(a))));
    }
    // Along (blue), across (green) and the whole (red).
    for (rgb, x, y, lift) in
        [([60, 120, 230], fx, 0.0, 0.0), ([60, 190, 90], 0.0, fy, 0.004), ([224, 60, 48], fx, fy, 0.008)]
    {
        let size = Vec3::new(libm::hypotf(x, y), 0.012, 0.03);
        let turn = steer * Quat::from_rotation_y(libm::atan2f(y, x));
        out.push(Prop {
            form: Form::Block,
            rgb,
            place: Transform { translation: on(0.5 * x, 0.5 * y) + Vec3::Y * lift, rotation: turn, scale: size },
        });
    }
}

/// Spawns the bench's props when it has just been built.
pub(crate) fn draw(
    mut commands: Commands,
    lab: Res<Lab>,
    mut looks: ResMut<Looks>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    if lab.drawn {
        return;
    }
    let cube = meshes.add(Cuboid::from_length(1.0));
    let lie = Quat::from_rotation_x(core::f32::consts::FRAC_PI_2);
    let drum = meshes.add(Cylinder::new(1.0, 1.0).mesh().resolution(48).build().rotated_by(lie));
    for (n, p) in props(&lab.rig).into_iter().enumerate() {
        let mesh = if p.form == Form::Block { cube.clone() } else { drum.clone() };
        let material = looks.material(&mut materials, p.rgb);
        commands.spawn((Drawn(None), Piece(n), Mesh3d(mesh), MeshMaterial3d(material), Placed::from(p.place)));
    }
}

/// Moves the bench's props to where the rig has them, and recolours those whose colour changed.
pub(crate) fn sync(
    lab: Res<Lab>,
    mut looks: ResMut<Looks>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut placed: Query<(&Piece, &mut Placed, &mut MeshMaterial3d<StandardMaterial>)>,
) {
    let now = props(&lab.rig);
    for (n, mut t, mut m) in &mut placed {
        let Some(p) = now.get(n.0) else { continue };
        *t = Placed::from(p.place);
        let material = looks.material(&mut materials, p.rgb);
        if m.0 != material {
            m.0 = material;
        }
    }
}
