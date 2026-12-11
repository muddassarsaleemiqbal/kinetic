//! The carrier's axle lines, as an all-terrain crane's: each wheel on independent double-wishbone suspension (a lower
//! and an upper arm hinged to the chassis, a knuckle on a ball joint at each arm's outer end), held in line by a
//! steering cylinder held at its length, and sprung by a hydropneumatic strut from the chassis to its lower arm. The
//! strut is a cylinder whose cap end feeds a gas accumulator through a damping orifice, its rod end a second, low-charged one (`oil::struts`), as an
//! all-terrain crane's suspension is (Liebherr's hydropneumatic axle suspension; the gas spring is the
//! accumulator's polytropic law, ISO 5596). Set up on its outriggers, the crane lifts its wheels clear and they hang
//! at their struts' full extension.
//!
//! Each wheel station is seven bodies and ten joints, three of them closing loops (the upper ball joint, the strut's
//! rod and the steering cylinder's outer ball), all within the station: a light branch of the chassis with blocks of its own.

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

/// The axle lines under a carrier of `length` at `origin`, spaced between its outriggers.
pub(super) fn axles(rig: &mut Rig<'_>, chassis: BodyId, origin: DVec3, length: f64) -> Option<Struts> {
    let lines = LINES.max(1);
    let span = length - 2.0 * (0.6 + WHEEL_RADIUS + 0.4);
    let spacing = span / f64::from(lines);
    let mut struts = Struts { joints: Vec::new() };
    for n in 0..lines {
        let x = -span / 2.0 + spacing * (f64::from(n) + 0.5);
        for side in [-1.0, 1.0] {
            struts.joints.push(station(rig, chassis, origin + DVec3::new(x, 0.0, 0.0), side)?);
        }
    }
    Some(struts)
}

/// One wheel station at `base` (the axle line's point on the ground under the chassis's centre line), on `side` (±1
/// along z). Returns its strut's slider.
fn station(rig: &mut Rig<'_>, chassis: BodyId, base: DVec3, side: f64) -> Option<JointId> {
    let p = |y: f64, z: f64| base + DVec3::new(0.0, y, side * z);
    let id = DQuat::IDENTITY;
    let out = DVec3::Z * side;
    let hinge = JointKind::Hinge { limits: None };
    // The wishbones, hinged to the chassis's brackets about x, each reaching out to its ball joint at z 0.9 m.
    let lower = rig.part(cuboid(0.12, 0.1, 0.6), Material::STEEL, p(0.4, 0.6), id)?;
    rig.joint(hinge, chassis, lower, p(0.4, 0.3), DVec3::X)?;
    let upper = rig.part(cuboid(0.1, 0.08, 0.5), Material::STEEL, p(0.85, 0.65), id)?;
    rig.joint(hinge, chassis, upper, p(0.85, 0.4), DVec3::X)?;
    // The knuckle between the ball joints, its steering arm reaching 0.3 m forward at mid-height.
    let knuckle = rig.part(cuboid(0.14, 0.55, 0.1), Material::STEEL, p(0.625, 0.95), id)?;
    rig.joint(JointKind::Ball, lower, knuckle, p(0.4, 0.9), out)?;
    rig.joint(JointKind::Ball, knuckle, upper, p(0.85, 0.9), out)?;
    // The wheel on its hub, about z.
    let centre = p(WHEEL_RADIUS, 1.25);
    let wheel = rig.part(cylinder(WHEEL_RADIUS, WHEEL_WIDTH), Material::RUBBER, centre, along(DVec3::Z))?;
    rig.joint(hinge, knuckle, wheel, centre, DVec3::Z)?;
    // The steering cylinder from the chassis to the steering arm, held at its length (its valve centred): ball joints
    // at both ends. An all-terrain crane steers each axle hydraulically; 100 mm across, 31 kg. (A 40 mm tie rod, 4.9
    // kg, pinned to the carrier's frame passed the core's mass ratio once the frame grew past 49 t, from scale 2.)
    let (inner, outer) = (p(0.6, 0.35) + DVec3::X * 0.3, p(0.6, 0.9) + DVec3::X * 0.3);
    let rod = rig.part(cylinder(0.05, 0.5), Material::STEEL, (inner + outer) * 0.5, along(out))?;
    rig.joint(JointKind::Ball, chassis, rod, inner, out)?;
    rig.joint(JointKind::Ball, rod, knuckle, outer, out)?;
    strut(rig, (chassis, lower), (p(1.25, 0.45), p(0.45, 0.75)))
}

/// A strut from `top` on the chassis to `bottom` on the lower arm, both pins about x: a barrel and a rod sliding in
/// it, built at its shortest (the slider's travel 0, full bump), so it extends `STRUT.2` to full droop.
fn strut(rig: &mut Rig<'_>, (chassis, arm): (BodyId, BodyId), (top, bottom): (DVec3, DVec3)) -> Option<JointId> {
    let (bore, rod, stroke) = STRUT;
    let length = (bottom - top).length();
    let u = (bottom - top).normalize_or(-DVec3::Y);
    let hinge = JointKind::Hinge { limits: None };
    let barrel =
        rig.part(cylinder(bore / 2.0 + 0.01, 0.55 * length), Material::STEEL, top + u * 0.275 * length, along(u))?;
    let rod_body =
        rig.part(cylinder(rod / 2.0, 0.55 * length), Material::STEEL, bottom - u * 0.275 * length, along(u))?;
    rig.joint(hinge, chassis, barrel, top, DVec3::X)?;
    let kind = JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(stroke)]) };
    let desc = rig.desc(kind, barrel, rod_body, top + u * 0.5 * length, u)?.with_friction(seal_friction(bore));
    let slider = rig.add(barrel, rod_body, &desc)?;
    rig.joint(hinge, rod_body, arm, bottom, DVec3::X)?;
    Some(slider)
}
