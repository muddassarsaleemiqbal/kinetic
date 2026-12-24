//! What a drawing shows of the bench's machines over their tracks: each is one box to the solver, that stands over its tracks as the whole machine's
//! mass does. The digger's arm and bucket and the dozer's blade are held as such a machine carries them on its way.

use kn_math::{DQuat, DVec3};
use kn_physics::Pose;
use kn_terrain_soil::SoilKind;

use super::run::Machine;
use crate::seen::{Moving, Piece};
use crate::terrain::trench::drawn::{bucket, over};
use crate::terrain::{dozer, drawn};
use crate::traction::crawler::Spec;
use crate::traction::excavator::machine::{HULL as DIGGER, LOWER};

/// Where the digger carries its bucket, in its hull's frame, m, and how far it curls it, rad: over the ground, tucked in under its stick.
const TUCKED: DVec3 = DVec3::new(4.3, 0.3, 0.0);
const CURLED: f64 = 0.7;

/// Draws `machine`, on tracks as `spec` has them whose shoes' underside is `bottom` over the middle of its hull at `hull`.
pub(super) fn show(machine: Machine, hull: &Pose, (spec, bottom): (&Spec, f64), out: &mut Moving) {
    match machine {
        Machine::Excavator => {
            let stand = hull.compose(&Pose::at(DVec3::Y * -LOWER));
            // Its chassis between the tracks, which its house turns on.
            out.blocks(&stand, &[(Piece::Painted, [0.8 * DIGGER.x, 0.6, 1.7], [0.0, 0.12, 0.0])]);
            // The bucket's lip is toward the machine.
            let turn = DQuat::from_rotation_y(core::f64::consts::PI) * DQuat::from_rotation_z(CURLED);
            let held = hull.compose(&Pose::new(TUCKED, turn));
            over(&stand, &held, out);
            bucket(&held, None, (SoilKind::Loam, 0.0), out);
        }
        Machine::Dozer => {
            drawn::dozer(hull, out);
            drawn::blade(hull, (dozer::EDGE, dozer::WIDTH), drawn::CARRIED, out);
        }
        Machine::Tractor => {
            // Its axles are its drums', as far under its frame as a wheeled one's are.
            let up = bottom + spec.radius + drawn::AXLE;
            let on = hull.compose(&Pose::at(DVec3::Y * up));
            let axle = |x: f64| DVec3::new(x * spec.run, -drawn::AXLE, 0.0);
            drawn::tractor(&on, [-0.5, 0.5].map(axle), out);
            drawn::guards(&on, axle(-0.5), out);
        }
    }
}
