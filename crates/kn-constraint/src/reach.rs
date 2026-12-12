//! The stops a coupling can reach in a substep.
//!
//! A stop's row is made when its joint is within the margin of it after its free motion (`rows.rs`): a step splits
//! where a joint's own rate would carry it further. A coupling's impulse moves joints its free motion does not show:
//! the joints it names (they keep their stop rows always), and every other joint of their trees, through the
//! response of the tree's mass matrix. A carriage under a geared one moves back as its rider is driven, `v_A =
//! −q̇_B / 2` for equal masses, and three carriages geared at 57.6 m/s carried the lower 0.1067 m in a 240 Hz step,
//! past a stop 0.105 m off that had no row (the round 16 review, finding 4).
//!
//! So each coupling's row is given, before the passes, its tree's response to a unit impulse along it (`M⁻¹ Jᵀ`, one
//! pass of the articulated-body method; Featherstone, *Rigid Body Dynamics Algorithms*, 2008, section 7.3), and the
//! impulse it would take alone, its velocity and position error over its own response: `Λ = (|J v| + |C| / h) /
//! (J M⁻¹ Jᵀ)`. Its kept impulse is not in it: that is held through the free motion as a force (`held.rs`), and the
//! velocities already carry it. A joint of response `rᵢ` per unit of coupling `i`'s impulse moves at most
//! `|q̇| + Σᵢ |rᵢ| Λᵢ`, every coupling's push summed (two on one tree, each geared to a rider on one carriage, carry it
//! 1.67 times as far as one: the round 18 review, finding 2), or at most `|q̇| + |Σᵢ rᵢ λᵢ|` with the couplings'
//! impulses `λ` solved together, whichever is more (their responses can oppose, and then together they push harder
//! than the sum of each alone: the round 19 review, finding 5), and is given its stop's row, a speculative inequality,
//! if that reaches the stop within the substep, read with its free motion's drift as every other row is.

use super::rows::{Kind, Owner, Row, Side, row_trees, sources, stop_row, stops};
use super::solve::first_contact;
use crate::part::Part;
use crate::view::View;
use kn_articulation::JointPos;

/// A stopped joint's response to one coupling: its joint, tree and link, its gaps to its lower and upper stops, its
/// rate now, the coupling's index, and its rate per unit of the coupling's impulse.
#[derive(Clone, Copy)]
struct Response {
    joint: usize,
    tree: usize,
    link: usize,
    gaps: [f64; 2],
    rate: f64,
    coupling: usize,
    per: f64,
}

/// The couplings' impulses: each one's alone, `Λ = (|J v| + |C| / h) / K_ii`, and theirs together.
struct Impulses {
    lone: Vec<f64>,
    together: Vec<f64>,
}

impl Part<'_> {
    /// Adds, ahead of the contacts, the stop rows that the island's couplings could carry a joint to within the
    /// substep (see the module documentation), each prepared.
    pub(crate) fn coupled_stops(&mut self, rows: &mut Vec<Row>) {
        let end = first_contact(rows);
        let couplings: Vec<Row> =
            rows.iter().take(end).filter(|r| matches!(r.owner, Owner::Coupling(_))).copied().collect();
        if couplings.is_empty() {
            return;
        }
        let h = self.h;
        let mut has: Vec<(usize, bool)> = rows
            .iter()
            .take(end)
            .filter_map(|r| match r.owner {
                Owner::Limit { joint, upper } => Some((joint, upper)),
                _ => None,
            })
            .collect();
        has.sort_unstable();
        let (mut responses, impulses) = self.coupling_responses(&couplings);
        // Each joint's reach: its rate and the larger of every coupling's lone push summed and their pushes together.
        responses.sort_by_key(|r| (r.joint, r.coupling));
        let mut added = Vec::new();
        let mut i = 0;
        while let Some(&first) = responses.get(i) {
            let (mut apart, mut joint) = (0.0, 0.0);
            while let Some(r) = responses.get(i).filter(|r| r.joint == first.joint) {
                apart += r.per.abs() * impulses.lone.get(r.coupling).copied().unwrap_or(0.0);
                joint += r.per * impulses.together.get(r.coupling).copied().unwrap_or(0.0);
                i += 1;
            }
            let reach = h * (first.rate + kn_math::det::max(apart, joint.abs()));
            for (upper, c) in [(false, first.gaps[0]), (true, first.gaps[1])] {
                if c < reach
                    && let Err(at) = has.binary_search(&(first.joint, upper))
                {
                    let lambda =
                        self.joints.get(first.joint).and_then(|j| j.lambda.get(3 + usize::from(upper)).copied());
                    added.push(stop_row(first.joint, (first.tree, first.link), upper, c, lambda.unwrap_or(0.0)));
                    has.insert(at, (first.joint, upper));
                }
            }
        }
        if added.is_empty() {
            return;
        }
        // Each is read with its free motion's drift, as the rows built before it were (`drift.rs`): without it a stop
        // the joint would not reach braked it from 38.6 to 30.8 m/s (the round 19 review, finding 6).
        for row in &mut added {
            row.c += row
                .sides
                .iter()
                .map(|s| match *s {
                    Side::Dof { tree, link, j } => self.dof_drift(tree, link, j, h),
                    _ => 0.0,
                })
                .sum::<f64>();
            self.prepare_row(row);
        }
        // The contacts' friction rows name their normal rows by place: they move along.
        let shift = added.len();
        for row in rows.iter_mut().skip(end) {
            if let Kind::Friction { normal, .. } = &mut row.kind {
                *normal += shift;
            }
        }
        rows.splice(end..end, added);
    }

    /// Each stopped joint's response to each coupling, read from its tree's response to a unit impulse along the
    /// coupling's row, and the couplings' impulses: each one's alone, and theirs together, `K λ = −(J v + C / h)` with
    /// `K = J M⁻¹ Jᵀ` among them read from the same responses. Where their responses oppose, together they push far
    /// harder than each alone: two whose cross term was −97.9 against diagonals of 102.1 carried a carriage 0.159 m in
    /// a substep where their lone pushes summed read 0.0065 m (the round 19 review, finding 5).
    fn coupling_responses(&mut self, couplings: &[Row]) -> (Vec<Response>, Impulses) {
        let (h, n) = (self.h, couplings.len());
        let dofs: Vec<Vec<(usize, usize, kn_math::DVec3)>> = couplings
            .iter()
            .map(|r| {
                r.sides
                    .iter()
                    .filter_map(|s| match *s {
                        Side::Dof { tree, link, j } => Some((tree, link, j)),
                        _ => None,
                    })
                    .collect()
            })
            .collect();
        let mut responses = Vec::new();
        let (mut lone, mut error, mut k) = (vec![0.0; n], vec![0.0; n], vec![0.0; n * n]);
        for (i, row) in couplings.iter().enumerate() {
            let v = self.row_velocity(row);
            for tree in row_trees(row).into_iter().flatten() {
                let (src, m) = sources(&row.sides, tree, 1.0);
                let Some(t) = self.trees.get_mut(tree) else { continue };
                t.propagate(src.get(..m).unwrap_or(&[]));
                for (c, sides) in dofs.iter().enumerate() {
                    for &(_, link, j) in sides.iter().filter(|d| d.0 == tree) {
                        if let (Some(l), Some(kc)) = (t.links.get(link), k.get_mut(i * n + c)) {
                            *kc += l.dyn_.dqd.dot(j);
                        }
                    }
                }
                for (link, l) in t.links.iter().enumerate() {
                    let Some((joint, desc)) = l.joint else { continue };
                    let (Some([lo, hi]), JointPos::Angle(q) | JointPos::Travel(q)) = (stops(desc.kind), l.q) else {
                        continue;
                    };
                    let (gaps, rate, per) = ([q - lo, hi - q], l.qd.x.abs(), l.dyn_.dqd.x);
                    responses.push(Response { joint, tree, link, gaps, rate, coupling: i, per });
                }
            }
            let kii = k.get(i * n + i).copied().unwrap_or(0.0);
            let e = v + row.c / h;
            if kii > 0.0
                && e.is_finite()
                && let (Some(a), Some(b)) = (lone.get_mut(i), error.get_mut(i))
            {
                *a = (v.abs() + row.c.abs() / h) / kii;
                *b = e;
            }
        }
        let mut together: Vec<f64> = error.iter().map(|e| -e).collect();
        let reference: Vec<f64> = (0..n).map(|i| k.get(i * n + i).copied().unwrap_or(0.0)).collect();
        if !crate::dense::solve_symmetric(&mut k, &mut together, &reference, n) {
            together.iter_mut().for_each(|x| *x = 0.0);
        }
        (responses, Impulses { lone, together })
    }
}
