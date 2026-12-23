//! Stones that lie on the ground without having been dug up, tipped there or fallen from a face, and where each stands, for a machine that breaks
//! them.

use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, Pose, Shape, World};
use kn_units::{Joules, Meters};

use super::dug::{Boulders, Dug, rock};
use crate::Rest;

/// How far off a stone's side a tool's point still stands on it, m: its own half width, and what the solver leaves between two bodies that touch.
const NEAR: f64 = 0.03;

impl Boulders {
    /// Lays a stone of half extents `half` at `pose` in `world`; `None` where that is no box, or the world took none.
    pub fn lay(&mut self, world: &mut World, half: DVec3, pose: Pose) -> Option<BodyId> {
        let shape = Shape::cuboid(half * 2.0);
        let body = world.add_body(&BodyDesc::dynamic(shape, rock(), pose)).ok()?;
        let rest = Rest::new(body, shape, rock().friction)?.through_loose();
        // What it stands on it presses no deeper than it lies.
        let floor = pose.position.y - (pose.rotation.inverse() * DVec3::Y).abs().dot(half);
        self.dug.push(Dug { body, rest, half, floor, struck: 0.0, slab: None });
        Some(body)
    }

    /// Each stone that is a body: it, the side of the cube it would make, and the point of its top over its middle.
    pub fn standing<'a>(&'a self, world: &'a World) -> impl Iterator<Item = (BodyId, Meters, DVec3)> + 'a {
        self.dug.iter().filter_map(|d| {
            let pose = world.pose(d.body)?;
            let up = pose.rotation.inverse() * DVec3::Y;
            // Up from its middle to the first of its faces.
            let reach = |a: f64, h: f64| if a.abs() > 1e-9 { h / a.abs() } else { f64::INFINITY };
            let high = reach(up.x, d.half.x).min(reach(up.y, d.half.y)).min(reach(up.z, d.half.z));
            Some((d.body, Meters::new(d.size()), pose.position + DVec3::Y * high))
        })
    }

    /// The stone a tool's point at `point` stands on or in.
    #[must_use]
    pub fn under(&self, world: &World, point: DVec3) -> Option<BodyId> {
        let on = |d: &&Dug| {
            let Some(pose) = world.pose(d.body) else { return false };
            let off = (pose.inverse().transform_point(point).abs() - d.half).max(DVec3::ZERO);
            off.length() < NEAR
        };
        self.dug.iter().find(on).map(|d| d.body)
    }

    /// A blow of `energy` by a tool `steel` across whose point is at `point`: whether it stood on a stone or a slab, and the pieces that broke into
    /// ([`Self::strike`], and `super::paving` for a slab).
    pub fn peck(&mut self, world: &mut World, point: DVec3, (energy, steel): (Joules, Meters)) -> (bool, Vec<BodyId>) {
        let Some(body) = self.under(world, point) else { return (false, Vec::new()) };
        if let Some(i) = self.dug.iter().position(|d| d.body == body && d.slab.is_some()) {
            return (true, self.drive_in(world, i, (point, energy, steel)));
        }
        (true, self.strike(world, body, energy))
    }
}
