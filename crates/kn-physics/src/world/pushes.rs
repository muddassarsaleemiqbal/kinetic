//! The forces a world's external rows put on its bodies, to draw or to add up: what the ground, the soil, a tool's cut,
//! a tyre or a rig pushes on each with.

use kn_articulation::ExternalSide;
use kn_math::DVec3;

use super::{BodyId, World};

/// One external row's force on one body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RowPush {
    /// The body.
    pub body: BodyId,
    /// The point it acts through, world, m.
    pub point: DVec3,
    /// The force over the last substep, world, N.
    pub force: DVec3,
}

impl World {
    /// Every external row's force on every body it acts on through a point, over the last substep, in the rows' order;
    /// moments and joints' own coordinates are left out.
    pub fn row_pushes(&self) -> impl Iterator<Item = RowPush> + '_ {
        let sides = self.externals.iter().flat_map(|e| e.sides.iter().flatten().map(move |s| (s, e.load)));
        sides.filter_map(|(side, load)| {
            let ExternalSide::Body { body, force, local, .. } = *side else { return None };
            let push = force * load;
            (push != DVec3::ZERO).then(|| RowPush {
                body: self.body_id(body),
                point: self.pose_of(body).transform_point(local),
                force: push,
            })
        })
    }
}
