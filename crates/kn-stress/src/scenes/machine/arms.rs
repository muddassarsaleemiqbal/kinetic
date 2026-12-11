//! Knuckle arms along the carrier's right side: four steel segments hinged in a vertical plane, each joint swung by
//! a pinned cylinder (a loop), and a telescopic tip on an inline cylinder.

use kn_math::DVec3;
use kn_physics::{BodyId, JointKind, Material};
use kn_units::Radians;

use super::frame::{Frame, pinned, ram};
use super::spec::Act;
use crate::rig::{Rig, along, cuboid};

/// The arms' cylinders' bore and rod, m: sized so the outstretched arm's moment about its base, about 25 kN·m, needs
/// under 160 bar on a 0.45 m lever (an 80 mm bore needed 230 bar, past the relief).
const ARM_BORE: f64 = 0.125;
const ARM_ROD: f64 = 0.07;

/// The segments' lengths, m, and each one's lean from the last, rad.
const SEGMENTS: [(f64, f64); 4] = [(1.6, 0.25), (1.4, 0.6), (1.2, 0.6), (1.0, 0.5)];

/// One knuckle: a segment, its hinge and the cylinder that swings it.
pub(super) struct Knuckle {
    /// The hinge, world.
    pub(super) hinge: DVec3,
    /// The segment's direction from its hinge.
    pub(super) dir: DVec3,
    /// The segment's length, m.
    pub(super) length: f64,
    /// The barrel's pin on the parent and the rod's pin on the segment, world.
    pub(super) pins: (DVec3, DVec3),
    /// The cylinder's stroke, m.
    pub(super) stroke: f64,
}

/// An arm's knuckles from its base pivot `base`, built retracted. Each cylinder's pins stand 0.18 m off the
/// segments, on the side that gives it the longer lever (the inside of a bend: on the outside, a pin 0.45 m along a
/// segment leaning 0.6 rad worked 31 mm off the hinge, almost at its dead centre), and its stroke ends where its
/// segment lies straight in line with its parent, or at 40 % of its length if that comes first: past straight the
/// lever shrinks towards the dead centre. A knuckle crane's arm likewise unfolds from its stowed bend to straight.
pub(super) fn knuckles(base: DVec3) -> Vec<Knuckle> {
    let mut out = Vec::with_capacity(SEGMENTS.len());
    let mut hinge = base;
    let mut angle: f64 = 0.0;
    // The parent's direction at each joint, for its cylinder's barrel pin.
    let mut parent_dir = DVec3::X;
    for (length, lean) in SEGMENTS {
        angle += lean;
        let dir = DVec3::new(libm::sin(angle), libm::cos(angle), 0.0);
        let side = DVec3::new(-dir.y, dir.x, 0.0);
        let pins = |off: f64| (hinge - parent_dir * 0.5 + side * off, hinge + dir * 0.45 + side * off);
        let place = |pins: (DVec3, DVec3)| {
            // The rod's pin with the segment turned straight in line with its parent.
            let straight = hinge + kn_math::DQuat::from_rotation_arc(dir, parent_dir) * (pins.1 - hinge);
            let retracted = (pins.1 - pins.0).length();
            let stroke = kn_math::det::min(0.4 * retracted, (straight - pins.0).length() - retracted);
            Knuckle { hinge, dir, length, pins, stroke: kn_math::det::max(stroke, 0.0) }
        };
        let (outer, inner) = (place(pins(0.18)), place(pins(-0.18)));
        let longer = |k: &Knuckle| lever(k, (k.pins.1 - k.pins.0).length());
        out.push(if longer(&inner) > longer(&outer) { inner } else { outer });
        parent_dir = dir;
        hinge += dir * length;
    }
    out
}

/// A pinned cylinder's lever about its knuckle's hinge when the cylinder is `length` long: the hinge's distance from
/// the cylinder's line, `r_p r_q sin Δ / length`, where `r_p` and `r_q` are the pins' distances from the hinge and
/// `Δ` the angle between them at the hinge (twice the triangle's area over its base; by the law of cosines,
/// `cos Δ = (r_p² + r_q² − length²) / (2 r_p r_q)`). Zero at a dead centre, where the cylinder lies through the
/// hinge and can no longer turn it.
pub(super) fn lever(k: &Knuckle, length: f64) -> f64 {
    let (rp, rq) = ((k.pins.0 - k.hinge).length(), (k.pins.1 - k.hinge).length());
    let cos = (rp * rp + rq * rq - length * length) / (2.0 * rp * rq);
    rp * rq * libm::sqrt(kn_math::det::max(1.0 - cos * cos, 0.0)) / length
}

/// `count` knuckle arms.
pub(super) fn arms(rig: &mut Rig<'_>, acts: &mut Vec<Act>, frame: &Frame, count: usize) -> Option<()> {
    let spacing = (frame.length - 1.0) / f64::from(u32::try_from(count.max(1)).ok()?);
    for n in 0..count {
        let x = -frame.length / 2.0 + 0.5 + spacing * (f64::from(u32::try_from(n).ok()?) + 0.5);
        arm(rig, acts, frame, frame.origin + DVec3::new(x, 1.85, 1.2))?;
    }
    Some(())
}

/// One arm from its base pivot `base`.
fn arm(rig: &mut Rig<'_>, acts: &mut Vec<Act>, frame: &Frame, base: DVec3) -> Option<()> {
    let mut parent = frame.chassis;
    let mut end = (base, DVec3::X);
    for k in knuckles(base) {
        let segment =
            rig.part(cuboid(k.length, 0.18, 0.14), Material::STEEL, k.hinge + k.dir * (k.length / 2.0), along(k.dir))?;
        let limits = Some([Radians::new(-1.7), Radians::new(1.7)]);
        rig.joint(JointKind::Hinge { limits }, parent, segment, k.hinge, DVec3::Z)?;
        pinned(rig, acts, (parent, segment), k.pins, (ARM_BORE, ARM_ROD, k.stroke, 4.0))?;
        parent = segment;
        end = (k.hinge + k.dir * k.length, k.dir);
    }
    tip(rig, acts, parent, end.0, end.1)
}

/// The telescopic tip: an extension sliding out of the last segment on an inline cylinder.
fn tip(rig: &mut Rig<'_>, acts: &mut Vec<Act>, last: BodyId, end: DVec3, dir: DVec3) -> Option<()> {
    let ext = rig.part(cuboid(0.9, 0.12, 0.1), Material::STEEL, end - dir * 0.25, along(dir))?;
    ram(rig, acts, (last, ext), (end, dir), (0.06, 0.04, 0.8, 5.0))
}
