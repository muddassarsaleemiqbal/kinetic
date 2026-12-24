//! What has no body of its own to draw: bench 3's tracks ([`tracks`]), the shunter's motors, points and stops ([`shunt`]), and bench 1: the belt with its marks and its
//! kerb, the wheel on its fork, and on the belt the friction ellipse and the ground's force in it. Each is a unit box or cylinder stretched to its size ([`Prop`], a plain function of
//! the rig), so a frame only moves them; one with no size is not seen.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{Pose, Shape};
use kn_shell::beat::seen;
use kn_shell::draw::{drum, f32_of};
use kn_shell::{BEAT, Dress, Leap, Placed, Wardrobe};
use kn_stress::machines::baler::Baler;
use kn_stress::machines::pto::PtoState;
use kn_stress::traction::bench::flat::{FlatTrack, Ground};

use crate::look::{LEFT, matt};
use crate::sim::{Farm, Monster, Rig};

mod shunt;
mod tracks;

/// The belt's length and width, m, and a mark's.
const BELT: [f32; 2] = [4.0, 1.4];
const MARKS: u8 = 4;
const MARK: f32 = 0.06;
/// What lies on the belt stops short of its sides: flush with them, two paints would lie in one plane.
const SEEN: f32 = 0.98;
/// Points round the ellipse.
const ROUND: u8 = 24;
/// An arrow's length for the wheel's whole load, m.
const ARROW: f32 = 1.0;
/// How far over the belt the arrows lie, m.
const LIFT: f32 = 0.012;
/// How far a prop goes in one beat at most: the belt at its fastest runs 0.93 m, and a mark come round again goes back
/// its length.
const LEAP: Leap = Leap(1.0);

/// How much darker than a drum its mark is, by which it is seen turning.
const DARKER: f32 = 0.25;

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
    pub(crate) place: Placed,
}

impl Form {
    /// What it is drawn with.
    pub(crate) fn dress(self, rgb: [u8; 3], wardrobe: &mut Wardrobe) -> Dress {
        let cube = Dress { leap: LEAP, ..wardrobe.plain(Shape::cuboid(DVec3::ONE), matt(rgb)) };
        match self {
            Self::Block => cube,
            Self::Drum => {
                let lie = Quat::from_rotation_y(core::f32::consts::FRAC_PI_2);
                let mesh = wardrobe.meshes.add(drum([0.5, 1.0], DARKER).rotated_by(lie));
                Dress { mesh, ..cube }
            }
        }
    }
}

fn block(rgb: [u8; 3], size: Vec3, at: Vec3) -> Prop {
    Prop { form: Form::Block, rgb, place: Transform::from_translation(at).with_scale(size).into() }
}

/// A `mark` on a `ground`, `share` of it seen.
fn faint(mark: [u8; 3], ground: [u8; 3], share: f32) -> [u8; 3] {
    // Weighed as light is, not as its bytes are.
    let of = |[r, g, b]: [u8; 3]| Color::srgb_u8(r, g, b).to_linear();
    let seen = Color::LinearRgba(of(ground).mix(&of(mark), share)).to_srgba().to_u8_array();
    let [r, g, b, _] = seen;
    [r, g, b]
}

/// The belt's colour under each ground.
const fn belt(ground: Ground) -> [u8; 3] {
    match ground {
        Ground::Dry | Ground::Kerb => [92, 92, 96],
        Ground::Wet => [52, 66, 84],
        Ground::Mud => [104, 72, 48],
    }
}

/// How much smaller the kerb is drawn than it is, m.
const WITHIN: f32 = 0.004;

/// Bench 1's props. The wheel's heading is `+x` and its left `−z`.
fn tyre(rig: &FlatTrack, speed: f64) -> Vec<Prop> {
    let (w, r) = (rig.wheel(), rig.reading());
    let [length, width] = BELT;
    let mut out = vec![block(belt(rig.setting().1), Vec3::new(length, 0.1, width), Vec3::new(0.0, -0.05, 0.0))];
    let run = f32_of(w.belt);
    let on = |x: f32| x.clamp(-0.5 * SEEN * length, 0.5 * SEEN * length);
    // A mark is as long as the way it goes in a beat, and as much fainter, as an eye or a shutter has it. Drawn sharp, the
    // four of them a metre apart flashed back and forth at the speeds that carry one half way to the next in a beat.
    let went = f32_of(r.speed.abs() * speed * BEAT.as_secs_f64());
    let mark = faint([206, 206, 196], belt(rig.setting().1), MARK / (MARK + went));
    for k in 0..MARKS {
        let x = (f32::from(k) - run).rem_euclid(length) - 0.5 * length;
        let [a, b] = [x - 0.5 * MARK, x + 0.5 * MARK + went].map(on);
        out.push(block(mark, Vec3::new(b - a, 0.006, SEEN * width), Vec3::new(0.5 * (a + b), 0.0, 0.0)));
    }
    // The kerb, and the next one round the belt, cut off at the belt's ends.
    for next in [0.0, length] {
        let (rise, [from, to]) = rig.kerb_at().map_or((0.0, [0.0; 2]), |(h, e)| (f32_of(h), e.map(f32_of)));
        let ends = [from + next, to + next].map(on);
        let [a, b] = ends;
        // A little less than the marks on the belt, which it runs over: no two faces in one plane (§1305).
        let size = Vec3::new((b - a - WITHIN).max(0.0), rise, SEEN * width - WITHIN);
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
        place: Transform { translation: centre, rotation: turned, scale: Vec3::new(radius, radius, wide) }.into(),
    };
    let rubber = if r.unseated { [150, 40, 34] } else { [38, 38, 42] };
    out.push(drum(rubber, free, wide));
    out.push(drum([188, 192, 200], rim, wide * 1.02));
    // A spoke, so its turning shows (inside the wheel once it turns too fast to be followed), and the fork.
    let share = seen(r.speed / w.size[0].max(0.1), speed);
    let spoke = if share > LEFT { [0.12 * rim * share, wide * 1.05] } else { [0.12 * rim * LEFT, wide * 0.9] };
    out.push(Prop {
        form: Form::Block,
        rgb: [70, 72, 78],
        place: Transform { translation: centre, rotation: turned, scale: Vec3::new(1.8 * rim, spoke[0], spoke[1]) }
            .into(),
    });
    for side in [-1.0, 1.0] {
        let arm = centre + steer * Vec3::new(0.0, 0.7 * free, side * (0.5 * wide + 0.06));
        let size = Vec3::new(0.08, 1.4 * free + 0.1, 0.05);
        out.push(Prop {
            form: Form::Block,
            rgb: [214, 168, 46],
            place: Transform { translation: arm, rotation: steer, scale: size }.into(),
        });
    }
    force(&mut out, (r.force, r.most, r.load), steer);
    out
}

/// Everything drawn for `rig` beside its bodies, always as many and in the same order.
pub(crate) fn props(rig: &Rig, speed: f64) -> Vec<Prop> {
    match rig {
        Rig::Tyre(rig) => tyre(rig, speed),
        Rig::Crawl(rig) => tracks::props(rig),
        // The rig's pad under the tyre, on its post.
        Rig::Corner(c) => c.pad().map_or_else(Vec::new, |at| {
            let at = at.as_vec3();
            vec![
                block([176, 178, 172], Vec3::new(0.46, 0.04, 0.42), at - Vec3::Y * 0.02),
                block([120, 122, 120], Vec3::new(0.12, 0.5, 0.12), at - Vec3::Y * 0.29),
            ]
        }),
        Rig::Farm(Farm::Baler(b)) => pto(b, speed),
        Rig::Railway(rig) => {
            let shunter = || rig.shunt().map(shunt::props);
            let hauls = || rig.hauls().map(|s| shunt::motors(s.world(), &s.driven()));
            let own = rig.hot().map(hot_box).or_else(|| rig.lamps().map(lamps)).or_else(shunter);
            own.or_else(hauls).unwrap_or_default()
        }
        Rig::Monster(m) => match &**m {
            Monster::Train(train) => shunt::motors(train.world(), &train.driven()),
            _ => Vec::new(),
        },
        _ => Vec::new(),
    }
}

/// The baler's PTO shaft: two tubes one in the other, a yoke at each end that turns with them, fainter the faster; broken or apart, its halves hang.
fn pto(b: &Baler, speed: f64) -> Vec<Prop> {
    let Some(s) = b.shaft() else { return Vec::new() };
    let [a, z] = s.at;
    let way = (z - a).normalize_or(DVec3::NEG_X);
    let whole = s.state == PtoState::Whole;
    let hangs = if whole { DVec3::ZERO } else { DVec3::NEG_Y * 0.25 };
    let share = seen(s.turned.1, speed);
    let mut out = Vec::new();
    for (end, along, radius, rgb) in [(a, way, 0.05, [226, 196, 52]), (z, -way, 0.042, [58, 58, 62])] {
        let (tip, half) = (end + along * (if whole { 0.6 * s.long.0 } else { 0.5 }) + hangs, end);
        let lies = tip - half;
        let turn = kn_math::DQuat::from_rotation_arc(DVec3::Z, lies.normalize_or(DVec3::Z));
        let pose = Pose::new(half + 0.5 * lies, turn);
        out.push(Prop {
            form: Form::Drum,
            rgb,
            place: Placed::of(&pose).scaled(Vec3::new(radius, radius, f32_of(lies.length()))),
        });
        // The yoke: a bar across the joint, inside the tube's own round once it turns too fast to follow.
        let spun = kn_math::DQuat::from_axis_angle(way, s.turned.0) * turn;
        let across = if share > LEFT { 0.14 } else { 0.07 };
        let size = Vec3::new(across, 0.045, 0.1);
        out.push(Prop {
            form: Form::Block,
            rgb: [150, 60, 44],
            place: Placed::of(&Pose::new(half, spun)).scaled(size),
        });
    }
    out
}

/// A hot axle box and the axle's end in it, by how hot that is: what the eye has of steel from its first dull red at 798 K (Draper) to orange. One of
/// each colour, and only the one it is has a size; the axle's end is gone once it has broken off.
fn hot_box((at, journal, gone): (Pose, f64, bool)) -> Vec<Prop> {
    let colours = [([58, 56, 54], 0.0), ([110, 26, 16], 798.0), ([190, 44, 20], 900.0), ([242, 110, 30], 1_000.0)];
    let next = colours.map(|c| c.1).into_iter().skip(1).chain([f64::INFINITY]);
    let place = |radius: f32, long: f32, seen: bool| {
        let scale = if seen { Vec3::new(radius, radius, long) } else { Vec3::ZERO };
        Placed::of(&at).scaled(scale)
    };
    // Its outer end just inside the wagon's side, not in one plane with it.
    let mut out = vec![Prop { form: Form::Drum, rgb: [74, 72, 70], place: place(0.17, 0.19, true) }];
    for ((rgb, from), to) in colours.into_iter().zip(next) {
        let seen = !gone && journal >= from && journal < to;
        out.push(Prop { form: Form::Drum, rgb, place: place(0.11, 0.3, seen) });
    }
    out
}

/// A level crossing's lights: on each post a board, and on it an amber lamp over two reds, bright where lit and dark where not; both are always there, and the one that is
/// not so has no size.
fn lamps(posts: [(DVec3, [bool; 3]); 2]) -> Vec<Prop> {
    let mut out = Vec::new();
    for ((at, lit), way) in posts.into_iter().zip([-1.0, 1.0]) {
        let put =
            |rgb, size: Vec3, off: DVec3| Prop { form: Form::Block, rgb, place: Placed::at(at + off).scaled(size) };
        out.push(put([60, 60, 62], Vec3::new(0.08, 2.0, 0.08), DVec3::new(way * 0.3, 0.9, 0.0)));
        out.push(put([24, 24, 26], Vec3::new(0.06, 0.6, 0.9), DVec3::new(way * 0.36, 1.9, 0.0)));
        let lamps = [
            ([255, 176, 32], [70, 48, 16], 0.14, 0.0),
            ([255, 40, 28], [70, 16, 12], -0.1, -0.25),
            ([255, 40, 28], [70, 16, 12], -0.1, 0.25),
        ];
        for ((bright, dark, up, aside), lit) in lamps.into_iter().zip(lit) {
            let off = DVec3::new(way * 0.4, 1.9 + up, aside);
            let size = |seen: bool| if seen { Vec3::new(0.05, 0.2, 0.2) } else { Vec3::ZERO };
            out.push(put(bright, size(lit), off));
            out.push(put(dark, size(!lit), off));
        }
    }
    out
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
    // Each a little larger every way than the last: a force that is all along or all across has two of them in one place.
    for (rgb, x, y, more) in
        [([60, 120, 230], fx, 0.0, 0.0), ([60, 190, 90], 0.0, fy, 0.004), ([224, 60, 48], fx, fy, 0.008)]
    {
        let size = Vec3::new(libm::hypotf(x, y), 0.012, 0.03) + Vec3::splat(more);
        let turn = steer * Quat::from_rotation_y(libm::atan2f(y, x));
        out.push(Prop {
            form: Form::Block,
            rgb,
            place: Transform { translation: on(0.5 * x, 0.5 * y) + Vec3::Y * more, rotation: turn, scale: size }.into(),
        });
    }
}
