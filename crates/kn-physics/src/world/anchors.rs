//! Each contact point's sticking anchor, kept from step to step (`docs/decisions.md` §37).
//!
//! Friction holds each substep's slip at zero but keeps no memory between steps, so a deep pile's unconverged slip
//! added up to a creep of 1 to 10 mm a second. A point that sticks keeps a material point on each body (Cundall and
//! Strack, "A discrete numerical model for granular assemblies", *Géotechnique* 29(1), 1979: the tangential spring
//! of a sticking contact), and the packed solver's biased pass draws the two back together (`kn-constraint`,
//! `lone/bundle.rs`, `anchor_pull`).

use rayon::prelude::*;

use super::World;

/// A point's anchor is released once its two anchors stand this far apart in the tangent plane, m: it has slid, held
/// at its cone (the contact research's detach slop, `docs/research/contact-model.md`).
const DETACH: f64 = 1e-3;
/// A point sticks when its friction is within this share of its cone: one at the cone slides.
const INSIDE: f64 = 1.0 - 1e-3;
/// Pairs a task takes at least.
const PAIRS_A_TASK: usize = 256;

impl World {
    /// At a step's end, each contact point's sticking anchor: kept while the point sticks (its friction strictly
    /// inside its cone and its anchors within [`DETACH`]), set afresh, at zero tangential error, where it sticks
    /// without one, and released where it slides, parts or rolls (a round side). A pair with no awake side was not
    /// solved and keeps its points as they were. Pair by pair, side by side.
    pub(crate) fn update_anchors(&mut self) {
        let (bodies, statics, trees) = (&self.bodies, &self.statics, &self.trees);
        let awake = |b: usize| match bodies.get(b).map(|e| e.place) {
            Some(kn_body::Place::Link { tree, .. }) => trees.get(tree).is_some_and(|t| !t.asleep),
            _ => false,
        };
        // Each pair's poses where it is used, in the one pass over the pairs: gathered first for every pair, they
        // were a list as long as the pile's pairs written and read each step.
        self.contacts.runs_mut().into_par_iter().with_min_len(PAIRS_A_TASK).for_each(|(p, run)| {
            if awake(p.a) || awake(p.b) {
                let (pa, pb) = (
                    kn_constraint::pose_of(bodies, statics, trees, p.a),
                    kn_constraint::pose_of(bodies, statics, trees, p.b),
                );
                for q in run {
                    anchor(q, &pa, &pb);
                }
            }
        });
    }
}

/// One point's anchor at its pair's poses `pa` and `pb` now.
fn anchor(p: &mut kn_contact::ContactPoint, pa: &kn_body::Pose, pb: &kn_body::Pose) {
    let [t1, t2] = p.lambda_t;
    let limit = INSIDE * p.friction * p.lambda_n;
    let stuck = p.lambda_n > 0.0 && t1 * t1 + t2 * t2 < limit * limit && p.round == [0.0, 0.0];
    if !stuck {
        p.anchored = false;
        return;
    }
    let n = p.normal;
    if p.anchored {
        let d = pb.transform_point(p.stick[1]) - pa.transform_point(p.stick[0]);
        if (d - n * d.dot(n)).length() <= DETACH {
            return;
        }
    }
    let xa = pa.transform_point(p.local_a);
    let xb = pb.transform_point(p.local_b);
    let on = xa + n * (xb - xa).dot(n);
    p.stick = [p.local_a, pb.inverse().transform_point(on)];
    p.anchored = true;
}
