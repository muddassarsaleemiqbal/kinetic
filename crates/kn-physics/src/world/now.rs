//! Each body's pose and motion at the step's start, read once from its tree into one flat list. The broad and
//! narrow phases and the waking read a body's pose and speed many times, once for each pair it is in, and each
//! read went from the body to its tree to its link, three loads far apart in memory: for a 10,000-box pile, some
//! 40,000 pairs' worth a step. Nothing in the list changes during the step's detection phases, which read it.

use super::World;
use kn_body::Place;
use kn_contact::Now;

impl World {
    /// A body read from its tree (the broad phase reads every body so, `World::refresh_bounds`).
    pub(super) fn now_of(&self, body: usize) -> Now {
        let Some(b) = self.bodies.get(body) else { return Now::default() };
        let reach = b.shape.local_half_extents().length();
        match b.place {
            Place::Static(s) => Now { pose: self.statics.get(s).copied(), reach, ..Now::default() },
            Place::Link { tree, link } => {
                let Some(t) = self.trees.get(tree) else { return Now::default() };
                let Some(l) = t.links.get(link) else { return Now::default() };
                let pose = b.pose_in(l.pose);
                let v = t.point_velocity(link, pose.position);
                Now { pose: Some(pose), v, w: l.v.ang, reach, tree: Some(tree), awake: !t.asleep }
            }
            Place::Removed => Now::default(),
        }
    }

    /// A body as it was at the step's start.
    pub(crate) fn now(&self, body: usize) -> Now {
        self.now.get(body).copied().unwrap_or_default()
    }
}
