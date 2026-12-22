//! Where a tyre's road comes into its wheel, for reading the wheel's stress. The rows act at the wheel's centre, which
//! moves the wheel as the road does but loads its rim nowhere: read there, the road and the hub would cancel at the hub
//! and the rim between them carry nothing. The load comes in at the bead seats, over the arc nearest the road
//! (`kn_tyre::patch::seat`).

use kn_math::DVec3;
use kn_physics::{BodyLoad, World};
use kn_tyre::patch::seat;

use super::Tyre;

/// The parts the arc is cut into: 10° each.
const PARTS: usize = 8;

impl Tyre {
    /// After the step: what to add to its wheel's loads ([`World::body_loads`]) so that the road's force comes in over
    /// the bead seats' arc instead of at the wheel's centre, added to `out`. The loads added sum to nothing, force and
    /// moment, so the wheel's equilibrium is as it was. None for a tyre clear of its road.
    pub fn seat(&self, world: &World, out: &mut Vec<BodyLoad>) {
        let [normal, along, across, ..] = self.rows;
        let mut rows = Vec::with_capacity(3);
        world.row_loads(normal, self.wheel, &mut rows);
        let (Some(pose), Some(pushed)) = (world.pose(self.wheel), rows.first().map(|l| l.force)) else { return };
        world.row_loads(along, self.wheel, &mut rows);
        world.row_loads(across, self.wheel, &mut rows);
        let force: DVec3 = rows.iter().map(|l| l.force).sum();
        // From the centre toward the patch, in the wheel's plane.
        let axle = pose.rotation * self.axle;
        let Some(down) = (axle * pushed.dot(axle) - pushed).try_normalize() else { return };
        let mut about = DVec3::ZERO;
        for (angle, share) in seat::<PARTS>() {
            let (sin, cos) = (libm::sin(angle.value()), libm::cos(angle.value()));
            let arm = (down * cos + axle.cross(down) * sin) * (0.5 * self.size.rim.value());
            about += arm.cross(force * share);
            out.push(BodyLoad { at: pose.position + arm, force: force * share, moment: DVec3::ZERO });
        }
        out.push(BodyLoad { at: pose.position, force: -force, moment: -about });
    }
}
