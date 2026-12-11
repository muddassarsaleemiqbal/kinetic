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
    let mut joint_at = base;
    let mut angle: f64 = 0.0;
    // The parent's direction at each joint, for its cylinder's barrel pin.
    let mut parent_dir = DVec3::X;
    let mut last = parent;
    for (length, lean) in SEGMENTS {
        angle += lean;
        let dir = DVec3::new(libm::sin(angle), libm::cos(angle), 0.0);
        let side = DVec3::new(-dir.y, dir.x, 0.0);
        let segment =
            rig.part(cuboid(length, 0.18, 0.14), Material::STEEL, joint_at + dir * (length / 2.0), along(dir))?;
        let limits = Some([Radians::new(-1.7), Radians::new(1.7)]);
        rig.joint(JointKind::Hinge { limits }, parent, segment, joint_at, DVec3::Z)?;
        let p = joint_at - parent_dir * 0.5 + side * 0.18;
        let q = joint_at + dir * 0.45 + side * 0.18;
        pinned(rig, acts, (parent, segment), (p, q), (ARM_BORE, ARM_ROD, 4.0))?;
        parent = segment;
        parent_dir = dir;
        last = segment;
        joint_at += dir * length;
    }
    tip(rig, acts, last, joint_at, parent_dir)
}

/// The telescopic tip: an extension sliding out of the last segment on an inline cylinder.
fn tip(rig: &mut Rig<'_>, acts: &mut Vec<Act>, last: BodyId, end: DVec3, dir: DVec3) -> Option<()> {
    let ext = rig.part(cuboid(0.9, 0.12, 0.1), Material::STEEL, end - dir * 0.25, along(dir))?;
    ram(rig, acts, (last, ext), (end, dir), (0.06, 0.04, 0.8, 5.0))
}
