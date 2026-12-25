//! Each body's pose and motion at the step's start, read once from its tree into one flat list. The broad and
//! narrow phases and the waking read a body's pose and speed many times, once for each pair it is in, and each
//! read went from the body to its tree to its link, three loads far apart in memory: for a 10,000-box pile, some
//! 40,000 pairs' worth a step. Nothing in the list changes during the step's detection phases, which read it.

use super::World;
use kn_body::Place;
use kn_contact::Now;

/// Each applied force's tree and its place in `World::pushes`, sorted: a body looks at its own tree's alone, where every body
/// of a scene of a hundred lorries looked at all their thousand.
pub(super) struct Pushed(Vec<(usize, usize)>);

impl Pushed {
    /// Those on `tree`.
    fn on(&self, tree: usize) -> &[(usize, usize)] {
        let from = self.0.partition_point(|&(t, _)| t < tree);
        let rest = self.0.get(from..).unwrap_or_default();
        rest.get(..rest.partition_point(|&(t, _)| t == tree)).unwrap_or_default()
    }
}

impl World {
    /// The forces applied for the coming step by the trees they push on as those stand now, in the order they were applied.
    pub(super) fn pushed_trees(&self) -> Pushed {
        let mut by: Vec<(usize, usize)> =
            self.pushes.iter().enumerate().filter_map(|(i, p)| Some((self.pushed(p.0)?.0, i))).collect();
        by.sort_unstable();
        Pushed(by)
    }

    /// A body read from its tree (the broad phase reads every body so, `World::refresh_bounds`), `pushed` the forces' trees.
    pub(super) fn now_of(&self, body: usize, pushed: &Pushed) -> Now {
        let Some(b) = self.bodies.get(body) else { return Now::default() };
        let reach = b.shape.local_half_extents().length();
        match b.place {
            Place::Static(s) => Now { pose: self.statics.get(s).copied(), reach, ..Now::default() },
            Place::Link { tree, link } => {
                let Some(t) = self.trees.get(tree) else { return Now::default() };
                let Some(l) = t.links.get(link) else { return Now::default() };
                let pose = b.pose_in(l.pose);
                let v = t.point_velocity(link, pose.position);
                if self.untouched(body) {
                    return Now {
                        pose: Some(pose),
                        v,
                        w: l.v.ang,
                        reach,
                        tree: Some(tree),
                        awake: !t.asleep,
                        push: 0.0,
                    };
                }
                let own = self.push_on(pushed.on(tree), pose.position, reach)
                    + self.drive_on(tree, link, pose.position, reach);
                // The tree's response, where it has more than one link (#102): the larger counts.
                let push = kn_math::det::max(own, self.kick_on(tree, link, pose.position, reach));
                Now { pose: Some(pose), v, w: l.v.ang, reach, tree: Some(tree), awake: !t.asleep, push }
            }
            Place::Removed => Now::default(),
        }
    }

    /// The most the forces applied for the coming step, `pushes` of them on its tree, change the speed of a point within `reach` of
    /// `at` over it (`World::apply_force`): each force's link's velocity change `|F| h / m` and its rate's change `|r ×
    /// F| h / I_min` times the point's distance from the link's centre, from the link's mass and inertia as they are
    /// now, as the step will use them (the round 15 review, finding 3: found when the force was applied, a mass set
    /// after it left the search ten times short). Exact for a lone body; for a body on another link of a pushed tree
    /// it is the pushed link's motion carried to the body's place as if the tree were rigid, an estimate (#83), and the
    /// tree's own response (`kicks.rs`, #102) counts where it is larger.
    fn push_on(&self, pushes: &[(usize, usize)], at: kn_math::DVec3, reach: f64) -> f64 {
        let h = self.settings.step.value();
        pushes
            .iter()
            .filter_map(|&(_, i)| {
                let &(body, point, force) = self.pushes.get(i)?;
                let (_, l) = self.pushed(body)?;
                let centre = l.pose.position;
                let least = kn_math::det::min(l.inertia.x, kn_math::det::min(l.inertia.y, l.inertia.z));
                let dv = if l.mass > 0.0 { force.length() * h / l.mass } else { 0.0 };
                let dw = if least > 0.0 { (point - centre).cross(force).length() * h / least } else { 0.0 };
                Some(dv + dw * ((at - centre).length() + reach))
            })
            .sum()
    }

    /// A pushed body's tree and link now.
    fn pushed(&self, body: usize) -> Option<(usize, &kn_articulation::Link)> {
        let Place::Link { tree, link } = self.bodies.get(body)?.place else { return None };
        Some((tree, self.trees.get(tree)?.links.get(link)?))
    }

    /// Whether a body of a tree a force was applied to for the coming step, or of an awake tree with a driven joint,
    /// will stray from the path its contacts were found for, or leave its bounds, by that force or drive: those bodies
    /// are looked at before the step, as every body is after one (round 14 review, finding 1; #83). The search was `elapsed`
    /// seconds before the step, `step` seconds long.
    pub(super) fn pushed_escaped(&self, (elapsed, step): (f64, f64)) -> bool {
        let driven = self.trees.iter().filter(|t| !t.asleep && self.driven(t) && !self.all_untouched(t));
        let by = self.pushed_trees();
        let mut trees: Vec<usize> = by.0.iter().map(|&(t, _)| t).collect();
        trees.dedup();
        let pushed = trees.iter().filter_map(|&t| self.trees.get(t));
        pushed.chain(driven).any(|t| {
            t.links.iter().any(|l| {
                core::iter::once(l.body).chain(l.riders.iter().map(|r| r.body)).any(|b| {
                    self.bodies.get(b).is_none_or(|e| self.broad.escaped(b, e, &self.now_of(b, &by), elapsed, step))
                })
            })
        })
    }

    /// A body as it was at the step's start.
    pub(crate) fn now(&self, body: usize) -> Now {
        self.now.get(body).copied().unwrap_or_default()
    }
}
