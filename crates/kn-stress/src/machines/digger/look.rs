//! What a drawing shows of the digger: its house with its cab, its engine's hood and its counterweight, its boom bent as such a boom is, its
//! stick, and its rams with their rods as far out as the solver has them. The solver's boxes for these are not drawn ([`Moving::clad`]).
//!
//! The pins are the solver's own ([`super::geometry`]); the sizes of the rest are **estimates** of the class.

use kn_math::DVec3;
use kn_physics::{Pose, World};

use super::build::{FOOT, Frame, HOUSE_AT, SPARE, bucket_pin};
use super::geometry::{
    self as arm, BOOM, BOOM_RAM, BOOM_RANGE, BUCKET_RAM, BUCKET_RANGE, EAR, Point, ROCKER_LENGTH, STICK, STICK_RAM,
    STICK_RANGE, TEETH,
};
use crate::seen::{Moving, Piece};
use crate::terrain::trench::house;

/// The house's drawing stands this far under its ring's middle, m ([`house`]).
const DECK: f64 = 0.6;
/// Where the boom bends, and how far its foot pin and its elbow are from its box's middle (`build.rs`), m.
const BEND: Point = [2.55, 0.5];
const BOOM_MIDDLE: Point = [0.5 * BOOM, 0.3];
/// How far along the stick from the elbow its box's middle is, m, and how far its tail goes back past the elbow.
const STICK_MIDDLE: f64 = 0.5 * STICK - 0.35;
const TAIL: f64 = 0.8;
/// The boom rams' distance to the side, m, and the rams' barrels across: a bore and its walls.
const ASIDE: f64 = 0.45;
const BARRELS: [f64; 3] = [0.15, 0.165, 0.145];

/// A point of the arm's plane as one of a body whose middle is at `middle` there.
fn of([x, y]: Point, middle: Point) -> DVec3 {
    DVec3::new(x - middle[0], y - middle[1], 0.0)
}

/// Where the boom's foot pin is on the house, in the house's frame, and `p` from there.
fn on_house([x, y]: Point) -> DVec3 {
    FOOT - HOUSE_AT + DVec3::new(x, y, 0.0)
}

/// The bucket's pin, and the ear its link pulls on, in its own frame.
#[must_use]
pub(super) fn ears() -> [DVec3; 2] {
    let pin = bucket_pin();
    // A quarter turn from its teeth (`arm::rocker`), its `x` looking the other way.
    let far = libm::hypot(TEETH[0], TEETH[1]);
    [pin, pin + DVec3::new(TEETH[1], TEETH[0], 0.0) * (EAR / far)]
}

/// Draws the digger of `frame` as its bodies stand, but for its tracks and the tool on its stick.
pub(super) fn show(frame: &Frame, world: &World, out: &mut Moving) {
    let b = &frame.bodies;
    let [Some(on), Some(boom), Some(stick)] = [b.house, b.boom, b.stick].map(|b| world.pose(b)) else { return };
    out.clad.extend([b.house, b.boom, b.stick]);
    let ring = -HOUSE_AT;
    house(&on.compose(&Pose::at(ring - DVec3::Y * DECK)), out);
    let foot = on_house([0.0, 0.0]);
    let across = 2.0 * ASIDE + 0.12;
    for z in [-0.33, 0.33] {
        // The boom's foot stands between two plates.
        out.blocks(&on, &[(Piece::Painted, [0.5, 0.66, 0.07], [foot.x - 0.02, foot.y - 0.2, z])]);
    }
    out.round(&on, Piece::Barrel, [0.8, 0.12], (foot, DVec3::Z));
    // Its exhaust.
    out.round(&on, Piece::Barrel, [0.5, 0.1], (ring + DVec3::new(-1.3, 1.3, 0.7), DVec3::Y));

    let at = |p| of(p, BOOM_MIDDLE);
    let [from, bend, elbow] = [[0.0, 0.0], BEND, [BOOM, 0.0]].map(at);
    out.beam(&boom, Piece::Painted, ([from, bend], DVec3::Z), [0.56, 0.46]);
    out.beam(&boom, Piece::Painted, ([bend, elbow], DVec3::Z), [0.46, 0.44]);
    out.round(&boom, Piece::Painted, [0.45, 0.5], (bend, DVec3::Z));
    out.round(&boom, Piece::Barrel, [across, 0.13], (at(BOOM_RAM[1]), DVec3::Z));
    let lug = at(STICK_RAM[0]);
    out.blocks(&boom, &[(Piece::Painted, [0.34, 0.36, 0.3], [lug.x, lug.y - 0.12, 0.0])]);
    out.round(&boom, Piece::Barrel, [0.5, 0.11], (elbow, DVec3::Z));

    let at = |p| of(p, [STICK_MIDDLE, 0.0]);
    let [tail, hip, wrist] = [[-TAIL, 0.02], [0.35, 0.02], [STICK, 0.0]].map(at);
    out.beam(&stick, Piece::Painted, ([tail, hip], DVec3::Z), [0.42, 0.38]);
    out.beam(&stick, Piece::Painted, ([hip, wrist], DVec3::Z), [0.34, 0.34]);
    let lug = at(BUCKET_RAM);
    out.blocks(&stick, &[(Piece::Painted, [0.26, 0.5, 0.2], [lug.x, lug.y - 0.2, 0.0])]);
    out.round(&stick, Piece::Barrel, [0.62, 0.1], (wrist, DVec3::Z));

    let ([low, high], [back, heel]) = (BOOM_RAM, STICK_RAM);
    let mut pins: Vec<([DVec3; 2], f64)> = Vec::new();
    for z in [-ASIDE, ASIDE] {
        let aside = DVec3::Z * z;
        let ends = [on.transform_point(on_house(low) + aside), boom.transform_point(of(high, BOOM_MIDDLE) + aside)];
        pins.push((ends, arm::boom_ram(BOOM_RANGE[0])));
    }
    let ends = [boom.transform_point(of(back, BOOM_MIDDLE)), stick.transform_point(at(heel))];
    pins.push((ends, arm::stick_ram(STICK_RANGE[1])));
    let [_, _, rocks, _] = frame.wears;
    if let Some(rocker) = world.joint_bodies(rocks).and_then(|(_, rocker)| world.pose(rocker)) {
        // Its eye is on the rocker's end.
        let eye = rocker.transform_point(DVec3::X * (0.5 * ROCKER_LENGTH));
        pins.push(([stick.transform_point(lug), eye], arm::bucket_ram(BUCKET_RANGE[1])));
    }
    let [boom, stick, bucket] = BARRELS;
    for ((ends, shut), (ram, wide)) in pins.into_iter().zip(frame.rams.iter().zip([boom, boom, stick, bucket])) {
        out.ram(ends, [shut - SPARE, wide]);
        out.clad.extend(world.joint_bodies(ram.joint).into_iter().flat_map(|(barrel, rod)| [barrel, rod]));
    }
}
