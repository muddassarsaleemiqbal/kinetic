//! What of bench 5's shunter, and of the locomotives there and on bench 6, has no body: the gear on each of its axles with its motor's pinion and armature, drawn before the
//! wheels so that they are seen; its buffers' heads where they are pressed to; the points' blades, the bar that draws them over and the drum of their machine's motor; and
//! its two buffer stops, one where the train has pushed it.

use bevy::prelude::*;
use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::{BodyId, Pose, World};
use kn_shell::Placed;
use kn_shell::draw::f32_of;
use kn_stress::traction::bench::rail::{Geared, Shunt};

use super::{Form, Prop};

/// A gear's radius, m; its pinion's is smaller by the ratio. Its middle across the track and its width, m.
const GEAR: [f64; 3] = [0.36, 1.18, 0.08];
/// An armature's radius and length, and its middle across the track, m.
const ARMATURE: [f64; 3] = [0.17, 0.22, 1.36];
/// How many times as fast as its axle a locomotive's motor turns: a whole number, so that it is known from how the axle stands.
const TIMES: f64 = 4.0;
const STEEL: [u8; 3] = [150, 152, 158];
const DARK: [u8; 3] = [70, 72, 78];
const COPPER: [u8; 3] = [184, 112, 62];
/// A blade's length, and its width and height, m: the running edge of the rail it lies against when it is over, half the
/// gauge out. The blades' stroke, m.
const BLADE: [f64; 3] = [8.0, 0.05, 0.12];
const HALF: f64 = 0.7175;
const STROKE: f64 = 0.15;
/// The machine's case, its place beside the toe, and the drum of its motor on it, m.
const CASE: [f64; 3] = [0.5, 0.35, 0.9];
const BESIDE: f64 = 2.2;
const DRUM: [f64; 2] = [0.14, 0.4];
/// A stop's beam and its two posts, m.
const BEAM: [f64; 3] = [0.3, 0.4, 2.4];
const POST: [f64; 3] = [0.24, 0.85, 0.2];
/// A buffer's head and its casing: each a radius and a length, m; the casing stands on the body's end, half a metre behind a free head.
const HEAD: [f64; 2] = [0.24, 0.04];
const CASING: [f64; 2] = [0.11, 0.5];

/// A block of `size` at `at`.
fn block(rgb: [u8; 3], size: [f64; 3], at: DVec3, turn: Quat) -> Prop {
    let place = Placed::at(at).turned(turn.as_dquat().normalize()).scaled(Vec3::from_array(size.map(f32_of)));
    Prop { form: Form::Block, rgb, place }
}

/// A drum of `radius` and `wide` about `z`, `turned` at `rate` about it.
fn drum(rgb: [u8; 3], [radius, wide]: [f64; 2], at: DVec3, (base, [turned, rate]): (Quat, [f64; 2])) -> Prop {
    let turn = base * Quat::from_rotation_z(f32_of(turned.rem_euclid(core::f64::consts::TAU)));
    let axis = base.as_dquat() * DVec3::Z;
    let place = Placed::at(at)
        .turned(turn.as_dquat().normalize())
        .whirling(axis * rate)
        .scaled(Vec3::from_array([radius, radius, wide].map(f32_of)));
    Prop { form: Form::Drum, rgb, place }
}

/// The shunter's parts, always as many and in the same order.
pub(super) fn props(s: &Shunt) -> Vec<Prop> {
    let mut out = Vec::new();
    gears(&mut out, s.world(), &s.motors());
    points(&mut out, s);
    for (face, way) in s.faces() {
        let turn = Quat::from_rotation_arc(Vec3::X, way.as_vec3());
        out.push(block([204, 52, 40], BEAM, face + way * (0.5 * BEAM[0]), turn));
        let across = way.cross(DVec3::Y);
        for side in [0.8, -0.8] {
            // Behind the beam and a little lower, so that no two faces lie in one plane.
            let foot =
                face + way * (BEAM[0] + 0.5 * POST[0]) + across * side - DVec3::Y * (face.y - 0.5 * POST[1] - 0.02);
            out.push(block([220, 220, 214], POST, foot, turn));
        }
    }
    for (head, way) in s.buffers() {
        let turn = Quat::from_rotation_arc(Vec3::Z, way.as_vec3());
        // A hair behind where it bears, so that two heads that touch do not lie in one plane.
        out.push(drum(DARK, HEAD, head - way * (0.5 * HEAD[1] + 0.002), (turn, [0.0; 2])));
        out.push(drum(STEEL, CASING, head - way * (HEAD[1] + 0.5 * CASING[1]), (turn, [0.0; 2])));
    }
    out
}

/// How the bogie over `axle` stands, the axle's own turning taken off: across the track, along it, and its turn.
fn stands(axle: &Pose) -> (DVec3, DVec3, DQuat) {
    let lies = axle.rotation * DVec3::Z;
    let along = DVec3::Y.cross(lies).normalize_or(DVec3::X);
    (lies, along, DQuat::from_mat3(&DMat3::from_cols(along, lies.cross(along), lies)))
}

/// The gears and motors of a locomotive whose solver has none: they go as its `axles` turn, the motors [`TIMES`] as fast.
pub(super) fn motors(world: &World, axles: &[BodyId]) -> Vec<Prop> {
    let geared = |&axle: &BodyId| {
        let (pose, (_, spin)) = (world.pose(axle)?, world.velocity(axle)?);
        let (lies, _, base) = stands(&pose);
        let rel = base.inverse() * pose.rotation;
        let angle = 2.0 * libm::atan2(rel.z, rel.w);
        Some(Geared { axle, turned: -TIMES * angle, rate: -TIMES * spin.dot(lies), ratio: TIMES })
    };
    let mut out = Vec::new();
    gears(&mut out, world, &axles.iter().filter_map(geared).collect::<Vec<_>>());
    out
}

/// Each axle's gear, and the pinion and armature that turn it, towards its bogie's middle.
fn gears(out: &mut Vec<Prop>, world: &World, motors: &[Geared]) {
    let [radius, across, wide] = GEAR;
    for (k, m) in motors.iter().enumerate() {
        let (Some(axle), Some((_, spin))) = (world.pose(m.axle), world.velocity(m.axle)) else { continue };
        let (lies, along, base) = stands(&axle);
        let base = base.as_quat();
        let pinion = radius / m.ratio;
        // The first axle of each bogie has its motor behind it, the last before it.
        let to = if k % 2 == 0 { -1.0 } else { 1.0 };
        let shaft = axle.position + along * (to * (radius + pinion + 0.004)) + lies * across;
        let turns = [-m.turned / m.ratio, spin.dot(lies)];
        out.push(drum(STEEL, [radius, wide], axle.position + lies * across, (base, turns)));
        out.push(drum(COPPER, [pinion, 1.3 * wide], shaft, (base, [m.turned, m.rate])));
        let [r, long, out_by] = ARMATURE;
        let end = shaft + lies * (out_by - across);
        out.push(drum(COPPER, [r, long], end, (base, [m.turned, m.rate])));
    }
}

/// The blades, their bar and their machine at the toe of the turnout, whose track runs along `x`.
fn points(out: &mut Vec<Prop>, s: &Shunt) {
    let ([turned, rate], over, toe) = s.machine();
    let [long, wide, high] = BLADE;
    // Straight on, the blade of the siding's side stands open by the stroke at its tip; over, the other does.
    for (side, open) in [(1.0, over), (-1.0, 1.0 - over)] {
        let tip = side * (HALF - 0.5 * wide - 0.01 - STROKE * open);
        let heel = side * (HALF - 0.5 * wide - 0.01);
        let turn = Quat::from_rotation_y(-f32_of(libm::atan2(heel - tip, long)));
        let at = DVec3::new(toe + 0.5 * long, -0.5 * high - 0.004, 0.5 * (tip + heel));
        out.push(block([198, 202, 208], [long, high, wide], at, turn));
    }
    let slid = STROKE * (over - 0.5);
    out.push(block([232, 190, 60], [0.06, 0.03, 3.2], DVec3::new(toe + 0.15, -0.09, 0.8 + slid), Quat::IDENTITY));
    let ground = DVec3::new(toe + 0.15, 0.0, BESIDE + 0.5);
    out.push(block([96, 104, 112], CASE, ground - DVec3::Y * 0.1, Quat::IDENTITY));
    out.push(drum(
        COPPER,
        DRUM,
        ground + DVec3::Y * (0.5 * CASE[1] - 0.1 + DRUM[0] + 0.02),
        (Quat::IDENTITY, [turned, rate]),
    ));
}
