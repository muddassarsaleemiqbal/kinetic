//! The carrier's four outriggers, as an all-terrain crane's: a box beam in two telescoping stages, each pushed out by
//! its own cylinder, a jack cylinder at the inner stage's end, and a float pad on a ball joint under the jack, so the
//! pad sits flat whatever the ground's slope (the outrigger design of six-axle all-terrain cranes: Liebherr LTM
//! 1300-6.2 and Tadano AC 7.450-1 data sheets give two-stage telescopic outrigger beams and pads on ball sockets).

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, JointKind, Material};

use super::frame::ram;
use super::spec::Act;
use crate::rig::{Rig, along, cuboid, cylinder};

/// The outriggers of a carrier of `length` at `origin`, 0.6 m in from each end.
pub(super) fn outriggers(
    rig: &mut Rig<'_>,
    acts: &mut Vec<Act>,
    chassis: BodyId,
    origin: DVec3,
    length: f64,
) -> Option<()> {
    let o = |x: f64, y: f64, z: f64| origin + DVec3::new(x, y, z);
    let id = DQuat::IDENTITY;
    let reach = length / 2.0 - 0.6;
    for (x, side) in [(-reach, -1.0), (-reach, 1.0), (reach, -1.0), (reach, 1.0)] {
        let out = DVec3::Z * side;
        // The outer stage in the chassis's outrigger box (its inner 0.1 m inside the chassis), then the inner stage in
        // it, 1.6 m and 1.8 m long, each 0.9 m out; each slider's frame where its two parts overlap.
        let outer = rig.part(cuboid(0.34, 0.34, 1.6), Material::STEEL, o(x, 1.6, side * 1.3), id)?;
        ram(rig, acts, (chassis, outer), (o(x, 1.6, side * 0.55), out), (0.1, 0.06, 0.9, 6.0))?;
        let inner = rig.part(cuboid(0.26, 0.26, 1.8), Material::STEEL, o(x, 1.6, side * 1.7), id)?;
        ram(rig, acts, (outer, inner), (o(x, 1.6, side * 1.6), out), (0.08, 0.05, 0.9, 7.0))?;
        // The jack's barrel stands in the inner stage's end, its rod 1.5 m long pushing down.
        let jack = rig.part(cuboid(0.25, 1.5, 0.25), Material::STEEL, o(x, 0.85, side * 2.5), id)?;
        ram(rig, acts, (inner, jack), (o(x, 1.55, side * 2.5), -DVec3::Y), (0.2, 0.14, 0.5, 7.0))?;
        let pad = rig.part(cylinder(0.4, 0.1), Material::STEEL, o(x, 0.051, side * 2.5), along(DVec3::Y))?;
        rig.joint(JointKind::Ball, jack, pad, o(x, 0.1, side * 2.5), DVec3::Y)?;
    }
    Some(())
}
