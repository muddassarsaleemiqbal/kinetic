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
//! velocities already carry it. A joint of response `r` per unit of that impulse moves at most `|q̇| + |r| Λ`, and is
//! given its stop's row, a speculative inequality, if that reaches the stop within the substep.

use super::rows::{Kind, Owner, Row, row_trees, sources, stop_row, stops};
use super::solve::first_contact;
use crate::part::Part;
use kn_articulation::{JointPos, Source};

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
        let mut added = Vec::new();
        for row in &couplings {
            let error = self.row_velocity(row).abs() + row.c.abs() / h;
            // Each tree's response to a unit impulse along the row, read where a stop could use it.
            let mut k = 0.0;
            let mut responses = Vec::new();
            for tree in row_trees(row).into_iter().flatten() {
                let (src, n) = sources(&row.sides, tree, 1.0);
                let Some(t) = self.trees.get_mut(tree) else { continue };
                t.propagate(src.get(..n).unwrap_or(&[]));
                for s in src.get(..n).unwrap_or(&[]) {
                    if let Source::Joint(link, j) = *s {
                        k += t.links.get(link).map_or(0.0, |l| l.dyn_.dqd.dot(j));
                    }
                }
                for (link, l) in t.links.iter().enumerate() {
                    let Some((ji, desc)) = l.joint else { continue };
                    let (Some([lo, hi]), JointPos::Angle(q) | JointPos::Travel(q)) = (stops(desc.kind), l.q) else {
                        continue;
                    };
                    responses.push((ji, tree, link, [q - lo, hi - q], l.qd.x.abs(), l.dyn_.dqd.x.abs()));
                }
            }
            if k <= 0.0 || !error.is_finite() {
                continue;
            }
            let impulse = error / k;
            for (ji, tree, link, gaps, rate, r) in responses {
                let reach = h * (rate + r * impulse);
                let [lower, upper_gap] = gaps;
                for (upper, c) in [(false, lower), (true, upper_gap)] {
                    if c < reach && has.binary_search(&(ji, upper)).is_err() {
                        let lambda = self.joints.get(ji).and_then(|j| j.lambda.get(3 + usize::from(upper)).copied());
                        added.push(stop_row(ji, (tree, link), upper, c, lambda.unwrap_or(0.0)));
                        if let Err(at) = has.binary_search(&(ji, upper)) {
                            has.insert(at, (ji, upper));
                        }
                    }
                }
            }
        }
        if added.is_empty() {
            return;
        }
        for row in &mut added {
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
}
