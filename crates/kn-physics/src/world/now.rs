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
                let push = self.push_on(tree, pose.position, reach);
                Now { pose: Some(pose), v, w: l.v.ang, reach, tree: Some(tree), awake: !t.asleep, push }
            }
            Place::Removed => Now::default(),
        }
    }

    /// The most the forces applied for the coming step change the speed of a point of tree `tree` within `reach` of
    /// `at` over it (`World::apply_force`): each force's link's velocity change and its rate's change times the point's
    /// distance from the link's centre. Exact for a lone body; for a body on another link of a pushed tree it is the
    /// pushed link's motion carried to the body's place as if the tree were rigid, an estimate (#83).
    fn push_on(&self, tree: usize, at: kn_math::DVec3, reach: f64) -> f64 {
        self.pushes
            .iter()
            .filter(|p| p.0 == tree)
            .map(|&(_, centre, dv, dw)| dv + dw * ((at - centre).length() + reach))
            .sum()
    }

    /// Whether a body of a tree a force was applied to for the coming step will stray from the path its contacts were
    /// found for, or leave its bounds, by that force: those bodies are looked at before the step, as every body is
    /// after one (round 14 review, finding 1).
    pub(super) fn pushed_escaped(&self) -> bool {
        if self.pushes.is_empty() {
            return false;
        }
        let (elapsed, step) = self.since_found();
        self.pushes.iter().filter_map(|p| self.trees.get(p.0)).any(|t| {
            t.links.iter().any(|l| {
                core::iter::once(l.body).chain(l.riders.iter().map(|r| r.body)).any(|b| {
                    self.bodies.get(b).is_none_or(|e| self.broad.escaped(b, e, &self.now_of(b), elapsed, step))
                })
            })
        })
    }

    /// A body as it was at the step's start.
    pub(crate) fn now(&self, body: usize) -> Now {
        self.now.get(body).copied().unwrap_or_default()
    }
}
