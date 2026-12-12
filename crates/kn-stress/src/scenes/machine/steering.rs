//! An axle line's steering, as an all-terrain crane's hydraulic axle steering: a relay lever on a vertical pin at the
//! front of the line's bracket, turned by the line's steering cylinder, and a tie rod from the lever's end to each
//! knuckle's steering arm, ball-jointed at both ends (an independently sprung axle's split track rod). The lever's end
//! moves across the carrier, and both tie rods pull their arms the same way, so both wheels steer together.
//!
//! The cylinder is built at mid-stroke with the wheels straight, so each line steers about 7.5° either way, no stop
//! touched while the wheels run straight (its slider's travel origin: `frame::ram_at`). It had been built retracted,
//! the wheels straight on its lower stop, and steered one way only (#80).

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, JointKind, Material};

use super::frame::pinned;
use super::spec::Act;
use crate::rig::{Rig, along, cuboid, cylinder};

/// The steering cylinder's bore, rod and stroke, m. A loaded 1.2 m tyre's scrub on concrete, about μ N times half its
/// width (0.9 × 50 kN × 0.175 m, 7.9 kN·m a wheel), is 26 kN on a 0.3 m steering arm, 67 kN at the cylinder for both
/// wheels through the lever: 93 bar on a 100 mm bore, under the relief's 160. A 60 mm stroke on the lever's 0.108 m
/// turns the arms about 15°, half each way from straight.
const STEER: (f64, f64, f64) = (0.1, 0.056, 0.06);

/// The steering of the line at `base` on its `bracket`, each side's steering arm and its ball joint's place (left, then
/// right).
pub(super) fn line(
    rig: &mut Rig<'_>,
    acts: &mut Vec<Act>,
    bracket: BodyId,
    base: DVec3,
    arms: [(BodyId, DVec3); 2],
) -> Option<()> {
    let p = |x: f64, y: f64, z: f64| base + DVec3::new(x, y, z);
    // The lever, pinned about y on the bracket's front face (x 0.15), its end 0.15 m ahead where both tie rods meet.
    let pivot = p(0.15, 0.55, 0.0);
    let lever = rig.part(cuboid(0.15, 0.26, 0.08), Material::STEEL, p(0.225, 0.55, 0.0), DQuat::IDENTITY)?;
    rig.joint(JointKind::Hinge { limits: None }, bracket, lever, pivot, DVec3::Y)?;
    let end = p(0.3, 0.6, 0.0);
    for (arm, ball) in arms {
        let rod =
            rig.part(cylinder(0.02, (ball - end).length()), Material::STEEL, (ball + end) * 0.5, along(ball - end))?;
        rig.joint(JointKind::Ball, lever, rod, end, ball - end)?;
        rig.joint(JointKind::Ball, rod, arm, ball, ball - end)?;
    }
    // The cylinder from the bracket's front face, 0.25 m to the left, to the lever 0.12 m ahead of its pin, below the
    // tie rods: a lever of 0.108 m about the pin.
    pinned(
        rig,
        acts,
        (bracket, lever),
        (p(0.15, 0.45, -0.25), p(0.27, 0.45, 0.0), DVec3::Y),
        (STEER.0, STEER.1, STEER.2, 6.0),
        STEER.2 / 2.0,
    )
}
