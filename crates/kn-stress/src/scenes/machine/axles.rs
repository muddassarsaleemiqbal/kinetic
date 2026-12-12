//! The carrier's axle lines, as an all-terrain crane's: each wheel on independent double-wishbone suspension (a lower
//! and an upper arm hinged to the chassis, a knuckle on a ball joint at each arm's outer end), steered through a tie
//! rod from the line's relay lever (`steering.rs`), and sprung by a hydropneumatic strut from the chassis to its lower arm. The
//! strut is a cylinder whose cap end feeds a gas accumulator through a damping orifice, its rod end a second, low-charged one (`oil::struts`), as an
//! all-terrain crane's suspension is (Liebherr's hydropneumatic axle suspension; the gas spring is the
//! accumulator's polytropic law, ISO 5596). Set up on its outriggers, the crane lifts its wheels clear and they hang
//! at their struts' full extension.
//!
//! Each axle line hangs from a bracket welded under the chassis (`bracket`), which carries its wishbones' pivots and
//! its steering (`steering.rs`) on its faces. Each wheel station is nine bodies (the upper wishbone an A-arm of two
//! legs and a cross-piece, welded, the strut passing between its legs; the wheel on a spindle welded to the knuckle)
//! and twelve joints, two of them closing loops (the upper ball joint and the strut's rod), all within the station;
//! the line's steering closes three more. Every part is outside every other it is not pinned to, and every pin on
//! both its parts' metal (`tests.rs`; the round 12 review, finding 9).

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, JointId, JointKind, Material};
use kn_units::Meters;

use super::frame::seal_friction;
use crate::rig::{Rig, along, cuboid, cylinder};

/// Axle lines at scale 1, and the wheel's radius and width, m: a 1.2 m tyre (a 16.00 R 25 crane tyre is 1.5 m).
const LINES: u32 = 6;
const WHEEL_RADIUS: f64 = 0.6;
const WHEEL_WIDTH: f64 = 0.35;
/// A strut's bore, rod and stroke, m.
pub(super) const STRUT: (f64, f64, f64) = (0.12, 0.08, 0.3);

/// The struts' joints (sliders, each a cylinder in the network).
pub(super) struct Struts {
    pub(super) joints: Vec<JointId>,
}

/// The spacing of the axle lines, m: an all-terrain crane's axles are about 1.65 m apart (a six-axle 300 t class
/// carrier's are 1.65 m; Liebherr LTM 1300-6.2 data sheet), so its 1.2 m wheels clear each other by 0.45 m.
pub(super) const SPACING: f64 = 1.65;

/// The carrier's length for `lines` axle lines: the lines, plus each end's outrigger box and its clearance, m.
pub(super) fn carrier_length(lines: u32) -> f64 {
    SPACING * f64::from(lines) + 2.0 * (0.6 + WHEEL_RADIUS + 0.4)
}

/// The axle lines a machine of scale `k` stands on: six, and six more with each step of scale, as a modular carrier
/// grows by axle lines.
pub(super) fn lines(k: u32) -> u32 {
    LINES * k.max(1)
}

/// `lines` axle lines under a carrier of `length` at `origin`, each its two wheel stations and its steering;
/// records each line's steering cylinder in `acts`.
pub(super) fn axles(
    rig: &mut Rig<'_>,
    acts: &mut Vec<super::spec::Act>,
    chassis: BodyId,
    (origin, length, lines): (DVec3, f64, u32),
) -> Option<Struts> {
    let lines = lines.max(1);
    let span = length - 2.0 * (0.6 + WHEEL_RADIUS + 0.4);
    let spacing = span / f64::from(lines);
    let mut struts = Struts { joints: Vec::new() };
    for n in 0..lines {
        let base = origin + DVec3::new(-span / 2.0 + spacing * (f64::from(n) + 0.5), 0.0, 0.0);
        let bracket = bracket(rig, chassis, base)?;
        let mut arms = [(bracket, base); 2];
        for (slot, side) in arms.iter_mut().zip([-1.0, 1.0]) {
            let (strut, arm, reach) = station(rig, bracket, base, side)?;
            struts.joints.push(strut);
            *slot = (arm, reach);
        }
        super::steering::line(rig, acts, bracket, base, arms)?;
    }
    Some(struts)
}

/// An axle line's bracket: a steel box welded under the chassis from its underside (1.35 m) down to 0.3 m, 0.3 m
/// along the carrier and 0.6 m across, so every pivot of the line (the wishbones' and the strut's on its side faces at
/// z ±0.3, the steering's on its front face) is on its metal. A welded part of the chassis: no moving part of its own.
fn bracket(rig: &mut Rig<'_>, chassis: BodyId, base: DVec3) -> Option<BodyId> {
    let at = base + DVec3::new(0.0, 0.825, 0.0);
    let bracket = rig.part(cuboid(0.3, 1.05, 0.6), Material::STEEL, at, DQuat::IDENTITY)?;
    rig.joint(JointKind::Fixed, chassis, bracket, base + DVec3::new(0.0, 1.35, 0.0), DVec3::X)?;
    Some(bracket)
}

/// One wheel station at `base` (the axle line's point on the ground under the chassis's centre line), on `side` (±1
/// along z), hung from its line's `bracket`. Returns its strut's slider, its steering arm and where the arm's ball
/// joint is.
fn station(rig: &mut Rig<'_>, bracket: BodyId, base: DVec3, side: f64) -> Option<(JointId, BodyId, DVec3)> {
    let p = |y: f64, z: f64| base + DVec3::new(0.0, y, side * z);
    let id = DQuat::IDENTITY;
    let out = DVec3::Z * side;
    let hinge = JointKind::Hinge { limits: None };
    // The wishbones, hinged to the bracket's side face about x, each reaching out to its ball joint at z 0.9 m: the
    // lower a bar, the upper an A-arm, two legs 0.22 m apart joined at their outer ends by a cross-piece carrying the
    // ball joint, the strut passing between its legs.
    let lower = rig.part(cuboid(0.12, 0.1, 0.6), Material::STEEL, p(0.4, 0.6), id)?;
    rig.joint(hinge, bracket, lower, p(0.4, 0.3), DVec3::X)?;
    let leg = |rig: &mut Rig<'_>, x: f64| {
        rig.part(cuboid(0.06, 0.08, 0.54), Material::STEEL, p(0.85, 0.57) + DVec3::X * x, id)
    };
    let (fore, aft) = (leg(rig, 0.11)?, leg(rig, -0.11)?);
    rig.joint(hinge, bracket, fore, p(0.85, 0.3) + DVec3::X * 0.11, DVec3::X)?;
    let upper = rig.part(cuboid(0.28, 0.08, 0.06), Material::STEEL, p(0.85, 0.87), id)?;
    // Welded as a tree, the fore leg holding the cross-piece and the cross-piece the aft leg: welded the other way
    // round, the aft leg's weld closed a loop between two trees, a body and six rows of its own a station.
    rig.joint(JointKind::Fixed, fore, upper, p(0.85, 0.84) + DVec3::X * 0.11, DVec3::X)?;
    rig.joint(JointKind::Fixed, upper, aft, p(0.85, 0.84) - DVec3::X * 0.11, DVec3::X)?;
    // The knuckle between the ball joints, its steering arm reaching 0.3 m forward at mid-height.
    let knuckle = rig.part(cuboid(0.14, 0.55, 0.1), Material::STEEL, p(0.625, 0.95), id)?;
    rig.joint(JointKind::Ball, lower, knuckle, p(0.4, 0.9), out)?;
    rig.joint(JointKind::Ball, knuckle, upper, p(0.85, 0.9), out)?;
    // The wheel turning about z on a spindle welded to the knuckle's outer face, reaching to the wheel's centre.
    let centre = p(WHEEL_RADIUS, 1.25);
    let spindle = rig.part(cylinder(0.06, 0.25), Material::STEEL, p(WHEEL_RADIUS, 1.125), along(DVec3::Z))?;
    rig.joint(JointKind::Fixed, knuckle, spindle, p(WHEEL_RADIUS, 1.0), DVec3::X)?;
    let wheel = rig.part(cylinder(WHEEL_RADIUS, WHEEL_WIDTH), Material::RUBBER, centre, along(DVec3::Z))?;
    rig.joint(hinge, spindle, wheel, centre, DVec3::Z)?;
    // The steering arm, welded to the knuckle at mid-height and reaching 0.3 m forward to its ball joint, which the
    // line's tie rod pulls along z to turn the knuckle about its kingpin (the line through its ball joints).
    let reach = p(0.6, 0.9) + DVec3::X * 0.3;
    let arm = rig.part(cuboid(0.3, 0.06, 0.06), Material::STEEL, p(0.6, 0.9) + DVec3::X * 0.15, id)?;
    rig.joint(JointKind::Fixed, knuckle, arm, p(0.6, 0.9), DVec3::X)?;
    let strut = strut(rig, (bracket, lower), (p(1.25, 0.3), p(0.45, 0.75)))?;
    Some((strut, arm, reach))
}

/// A strut from `top` on the bracket to `bottom` on the lower arm, its eyes as a cylinder's (`frame::pinned`: a cross
/// at the top, a ball at the bottom, its pin about x): a barrel and a rod sliding in it, built at its shortest (the
/// slider's travel 0, full bump), so it extends `STRUT.2` to full droop.
fn strut(rig: &mut Rig<'_>, (chassis, arm): (BodyId, BodyId), (top, bottom): (DVec3, DVec3)) -> Option<JointId> {
    let (bore, rod, stroke) = STRUT;
    let length = (bottom - top).length();
    let u = (bottom - top).normalize_or(-DVec3::Y);
    let barrel =
        rig.part(cylinder(bore / 2.0 + 0.01, 0.55 * length), Material::STEEL, top + u * 0.275 * length, along(u))?;
    let rod_body =
        rig.part(cylinder(rod / 2.0, 0.55 * length), Material::STEEL, bottom - u * 0.275 * length, along(u))?;
    super::frame::base_eye(rig, (chassis, barrel), (top, DVec3::X, u), rod)?;
    let kind = JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(stroke)]) };
    let desc = rig.desc(kind, barrel, rod_body, top + u * 0.5 * length, u)?.with_friction(seal_friction(bore));
    let slider = rig.add(barrel, rod_body, &desc)?;
    rig.joint(JointKind::Ball, rod_body, arm, bottom, u)?;
    Some(slider)
}
