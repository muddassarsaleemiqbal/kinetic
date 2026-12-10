//! Each body's pose and motion at the step's start, read once from its tree into one flat list. The broad and
//! narrow phases and the waking read a body's pose and speed many times, once for each pair it is in, and each
//! read went from the body to its tree to its link, three loads far apart in memory: for a 10,000-box pile, some
//! 40,000 pairs' worth a step. Nothing in the list changes during the step's detection phases, which read it.

use kn_math::DVec3;
use rayon::prelude::*;

use super::{Place, World};
use crate::pose::Pose;

/// Bodies per task when gathering.
const CHUNK: usize = 256;

/// A body at the step's start.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Now {
    /// Its pose (`None` for a removed body).
    pub(crate) pose: Option<Pose>,
    /// The velocity of its origin and its angular velocity (zero for a static body).
    pub(crate) v: DVec3,
    pub(crate) w: DVec3,
    /// Its farthest point from its origin.
    pub(crate) reach: f64,
    /// Its tree, if it is a link of one, and whether that tree is awake.
    pub(crate) tree: Option<usize>,
    pub(crate) awake: bool,
}

impl Now {
    /// The fastest any of its points moves: `|v| + |ω| r`.
    pub(crate) fn speed(&self) -> f64 {
        self.v.length() + self.w.length() * self.reach
    }
}

impl World {
    /// Reads every body's pose and motion for the step.
    pub(crate) fn gather_now(&mut self) {
        let mut now = core::mem::take(&mut self.now);
        now.resize(self.bodies.len(), Now::default());
        now.par_iter_mut().enumerate().with_min_len(CHUNK).for_each(|(b, slot)| *slot = self.now_of(b));
        self.now = now;
    }

    fn now_of(&self, body: usize) -> Now {
        let Some(b) = self.bodies.get(body) else { return Now::default() };
        let reach = b.shape.local_half_extents().length();
        match b.place {
            Place::Static(s) => Now { pose: self.statics.get(s).copied(), reach, ..Now::default() },
            Place::Link { tree, link } => {
                let Some(t) = self.trees.get(tree) else { return Now::default() };
                let Some(l) = t.links.get(link) else { return Now::default() };
                let v = t.point_velocity(link, l.pose.position);
                Now { pose: Some(l.pose), v, w: l.v.ang, reach, tree: Some(tree), awake: !t.asleep }
            }
            Place::Removed => Now::default(),
        }
    }

    /// A body as it was at the step's start.
    pub(crate) fn now(&self, body: usize) -> Now {
        self.now.get(body).copied().unwrap_or_default()
    }
}
