//! The loads of a body's joints and contacts, for whoever reads the stress in it.

use kn_math::DVec3;

use super::Solver;
use crate::rows::State;

/// One reaction load acting on a body (world frame): its point of application, force (N), and moment (N·m).
#[derive(Clone, Copy, Debug, Default)]
pub struct ReactionLoad {
    /// World point of application, m.
    pub at: DVec3,
    /// World force on the body, N.
    pub force: DVec3,
    /// World moment on the body about `at`, N·m.
    pub moment: DVec3,
}

/// Pre-built per-body adjacency index of joints, ground contacts, and pair contacts for O(degree) reaction queries.
#[derive(Clone, Debug, Default)]
pub struct ReactionIndex {
    pub(crate) joints: Vec<Vec<usize>>,
    pub(crate) ground: Vec<Vec<usize>>,
    pub(crate) pairs: Vec<Vec<usize>>,
}

impl Solver {
    /// Builds an adjacency index of active joints, ground contacts, and pair contacts per solver body.
    #[must_use]
    pub fn reaction_index(&self) -> ReactionIndex {
        let n = self.bodies.len();
        let mut joints = vec![Vec::new(); n];
        for (ji, j) in self.joints.iter().enumerate() {
            if let Some(list) = joints.get_mut(j.a) {
                list.push(ji);
            }
            if let Some(list) = joints.get_mut(j.b) {
                list.push(ji);
            }
        }
        let mut ground = vec![Vec::new(); n];
        for (ci, c) in self.contacts.iter().enumerate() {
            if c.state != State::Off
                && let Some(list) = ground.get_mut(c.body)
            {
                list.push(ci);
            }
        }
        let mut pairs = vec![Vec::new(); n];
        for (pi, p) in self.pairs.contacts.iter().enumerate() {
            if p.body_a != usize::MAX
                && let Some(list) = pairs.get_mut(p.body_a)
            {
                list.push(pi);
            }
            if let Some(list) = pairs.get_mut(p.body_b) {
                list.push(pi);
            }
        }
        ReactionIndex { joints, ground, pairs }
    }

    /// Collects all joint and contact reaction loads acting on model body `body` using `index`.
    pub fn indexed_loads(&self, index: &ReactionIndex, body: usize, out: &mut Vec<ReactionLoad>) {
        out.clear();
        let Some(&m) = self.members.get(body) else { return };
        let g = m.group;
        let h = self.settings.step;
        if h <= 0.0 {
            return;
        }
        for &ji in index.joints.get(g).into_iter().flatten() {
            let Some(j) = self.joints.get(ji) else { continue };
            if j.reaction_force == DVec3::ZERO && j.reaction_moment == DVec3::ZERO {
                continue;
            }
            let sign = if j.b == g { 1.0 } else { -1.0 };
            out.push(ReactionLoad {
                at: j.reaction_at,
                force: j.reaction_force * sign,
                moment: j.reaction_moment * sign,
            });
        }
        for &ci in index.ground.get(g).into_iter().flatten() {
            let Some(c) = self.contacts.get(ci) else { continue };
            let force = DVec3::new(c.impulse[1], c.impulse[0], c.impulse[2]) / h;
            if force != DVec3::ZERO {
                out.push(ReactionLoad { at: c.point, force, moment: DVec3::ZERO });
            }
        }
        for &pi in index.pairs.get(g).into_iter().flatten() {
            let Some(p) = self.pairs.contacts.get(pi) else { continue };
            let f_on_b = (p.normal * p.impulse[0] + p.t1 * p.impulse[1] + p.t2 * p.impulse[2]) / h;
            if f_on_b == DVec3::ZERO {
                continue;
            }
            if p.body_b == g {
                out.push(ReactionLoad { at: p.point_b, force: f_on_b, moment: DVec3::ZERO });
            } else {
                out.push(ReactionLoad { at: p.point_a, force: -f_on_b, moment: DVec3::ZERO });
            }
        }
    }
}
