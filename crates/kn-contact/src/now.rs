//! Each body's pose and motion at the step's start, read once from its tree into one flat list. The broad and
//! narrow phases and the waking read a body's pose and speed many times, once for each pair it is in, and each
//! read went from the body to its tree to its link, three loads far apart in memory: for a 10,000-box pile, some
//! 40,000 pairs' worth a step. Nothing in the list changes during the step's detection phases, which read it.

use kn_body::Pose;
use kn_math::DVec3;

/// A body at the step's start.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Now {
    /// Its pose (`None` for a removed body).
    pub pose: Option<Pose>,
    /// The velocity of its origin (zero for a static body).
    pub v: DVec3,
    /// Its angular velocity (zero for a static body).
    pub w: DVec3,
    /// Its farthest point from its origin.
    pub reach: f64,
    /// Its tree, if it is a link of one.
    pub tree: Option<usize>,
    /// Whether that tree is awake.
    pub awake: bool,
    /// The most a force applied for the coming step changes the speed of any of its points over the step, m/s: a
    /// velocity it does not have yet, which the path check and the search's reach count (round 14 review, finding 1).
    pub push: f64,
}

impl Now {
    /// The fastest any of its points moves over the coming step: `|v| + |ω| r`, and what a force applied for it adds.
    #[must_use]
    #[inline]
    pub fn speed(&self) -> f64 {
        self.v.length() + self.w.length() * self.reach + self.push
    }
}
