//! A block's equality rows factorised once a substep, and its other rows solved on their Schur complement.
//!
//! A block's matrix `A` is formed once a substep (`Part::joint_blocks`) and solved three times in it: the biased pass,
//! the projection and the relaxing pass, each an active-set method whose every step factorised the free rows anew,
//! `O(n³)` (decisions §31: scene A's six wheel-station blocks of about 35 rows took 0.53 ms of its 1.5 ms a step so).
//! But most of a block's rows are equalities (a loop joint's, a coupling's), always free, and only a few are limits,
//! dry friction or rope spans, whose state the active set decides. With the rows split so, `E` and `I`,
//!
//! ```text
//! [A_EE A_EI] [x_E]   [b_E]
//! [A_IE A_II] [x_I] = [b_I]
//! ```
//!
//! eliminates `x_E = A_EE⁺ (b_E − A_EI x_I)` and leaves `S x_I = b_I − A_IE A_EE⁺ b_E` in the few `I` rows, with
//! `S = A_II − A_IE A_EE⁺ A_EI` the Schur complement (block Gaussian elimination; Golub & Van Loan, *Matrix
//! Computations*, 4th ed., section 3.2.11). The active set runs on `S` alone, a free equality row's state never
//! changing, so each solve costs two substitutions through the factorisation of `A_EE` kept for the substep, `O(n²)`,
//! and a factorisation of at most `I`'s size. The answer is the block's answer, to rounding.
//!
//! `A_EE⁺` is the factorisation's least answer, its dependent rows dropped (`dense.rs`): a planar linkage's pin rows
//! out of its plane and a self-stress among slings are dependent within the equality rows alone, and are dropped from
//! them as before. A limit or friction row dependent on the equalities has a Schur diagonal of rounding: the
//! dependence then reaches across the two parts, the least answer on `S` alone is not the block's, and each answer on
//! `S` is leaned to the block's (`lean.rs`). Rows dependent among the other rows alone (a slider's stops and its
//! seal friction) are dropped from `S` as before: there its least answer is the block's.

use super::super::dense::{Factor, at, dot};
use super::kept::Kept;
use super::lean::Lean;
use super::{REGULARISE, Terms, active_set_of, sparse};
use crate::rows::{Kind, Row};

/// A block's equality rows factorised and its other rows' Schur complement (see the module documentation).
#[derive(Clone, Debug, Default)]
pub struct Reduced {
    /// The block's equality rows and its others, by place in the block.
    pub(crate) eq: Vec<usize>,
    pub(crate) ineq: Vec<usize>,
    /// `A_EE`, regularised as a block's solve regularises it, factorised.
    factor: Factor,
    /// `A_EE⁺ A_EI`, a column for each other row (`eq.len()` values each).
    w: Vec<Vec<f64>>,
    /// The Schur complement `A_II − A_IE A_EE⁺ A_EI` (row-major), its diagonal regularised as `A_II`'s.
    s: Vec<f64>,
}

impl Reduced {
    /// Whether a block of `rows` (`members`, by row index) may have one: it has an equality row, and no compliant coupling's.
    ///
    /// A compliant coupling's rows are always free, as the equalities are, but their compliance reaches across its
    /// rows (`Part::solve_blocks`) and they are never projected: such a block is solved whole, and projected by its
    /// parts (`Block::parts`).
    pub(super) fn may(rows: &[Row], members: &[usize]) -> bool {
        let any = |is: fn(&Kind) -> bool| members.iter().filter_map(|&r| rows.get(r)).any(|row| is(&row.kind));
        any(|k| matches!(k, Kind::Equality)) && !any(|k| matches!(k, Kind::Compliant { .. }))
    }

    /// The reduction of a block of `rows` (`members`, by row index) with matrix `a` and free diagonals `free`, or
    /// `None` if it has no equality row, its matrix is not finite
    /// (the active set then runs on the whole block).
    pub(super) fn new(rows: &[Row], members: &[usize], a: &[f64], free: &[f64]) -> Option<Self> {
        if !Self::may(rows, members) {
            return None;
        }
        let n = members.len();
        let (eq, ineq): (Vec<usize>, Vec<usize>) = (0..n).partition(|&k| {
            members.get(k).and_then(|&r| rows.get(r)).is_some_and(|row| matches!(row.kind, Kind::Equality))
        });
        let ne = eq.len();
        let mut aee = vec![0.0; ne * ne];
        for (r, &i) in eq.iter().enumerate() {
            for (c, &k) in eq.iter().enumerate() {
                let extra = if r == c { at(a, n, i, i).abs() * REGULARISE } else { 0.0 };
                if let Some(slot) = aee.get_mut(r * ne + c) {
                    *slot = at(a, n, i, k) + extra;
                }
            }
        }
        let reference: Vec<f64> = eq.iter().map(|&k| free.get(k).copied().unwrap_or(0.0)).collect();
        let factor = Factor::factorise(aee, &reference, ne)?;
        // Each other row's entries beside the equality rows, `A_IE`, and `W = A_EE⁺ A_EI`, a row of each to a row.
        let beside: Vec<Vec<f64>> = ineq.iter().map(|&i| eq.iter().map(|&e| at(a, n, i, e)).collect()).collect();
        let w: Vec<Vec<f64>> = beside
            .iter()
            .map(|row| {
                let mut col = row.clone();
                factor.solve(&mut col);
                col
            })
            .collect();
        // `S` below its diagonal, and the same above it: symmetric to the last digit, as rounding would not leave it.
        let m = ineq.len();
        let mut s = vec![0.0; m * m];
        for (r, (&i, row)) in ineq.iter().zip(&beside).enumerate() {
            for (c, (&k, col)) in ineq.iter().zip(&w).enumerate().take(r + 1) {
                let extra = if r == c { at(a, n, i, i).abs() * REGULARISE } else { 0.0 };
                let v = at(a, n, i, k) + extra - dot(row, col);
                for place in [r * m + c, c * m + r] {
                    if let Some(slot) = s.get_mut(place) {
                        *slot = v;
                    }
                }
            }
        }
        Some(Self { eq, ineq, factor, w, s })
    }

    /// `A_EE⁺ b_E` for the block's right-hand side `b` (by place), and with it the other rows' reduced right-hand side
    /// `b_I − A_IE A_EE⁺ b_E`.
    fn eliminate(&self, a: &[f64], n: usize, b: &[f64]) -> (Vec<f64>, Vec<f64>) {
        let mut y: Vec<f64> = self.eq.iter().map(|&i| b.get(i).copied().unwrap_or(0.0)).collect();
        self.factor.solve(&mut y);
        let reduced = self
            .ineq
            .iter()
            .map(|&i| {
                let coupled: f64 = self.eq.iter().zip(&y).map(|(&e, &ye)| at(a, n, i, e) * ye).sum();
                b.get(i).copied().unwrap_or(0.0) - coupled
            })
            .collect();
        (y, reduced)
    }

    /// What its answers are leaned by, for the equality rows' own answer `y`.
    pub(super) fn lean<'a>(&'a self, y: &'a [f64]) -> Lean<'a> {
        Lean { w: &self.w, y }
    }

    /// The block's impulses for `w = base + M x` (`M` the block's regularised matrix `a` with each row's compliance
    /// `terms[k].soft` on its diagonal): zero on every free row and pushing outward at the bounds, the equality rows
    /// always free; as `active_set` on the whole block (`alone`, each row's diagonal with its bodies free; `start`,
    /// its impulses so far).
    pub(super) fn solve(
        &self,
        a: &[f64],
        base: &[f64],
        (terms, alone): (&[Terms], &[f64]),
        (start, kept): (&[f64], &mut Kept),
    ) -> Vec<f64> {
        let n = base.len();
        // A_EE x_E + A_EI x_I = −base_E.
        let minus: Vec<f64> = base.iter().map(|b| -b).collect();
        let (y, reduced) = self.eliminate(a, n, &minus);
        let mut x = vec![0.0; n];
        if self.ineq.is_empty() {
            for (&i, &yi) in self.eq.iter().zip(&y) {
                if let Some(slot) = x.get_mut(i) {
                    *slot = yi;
                }
            }
            return x;
        }
        // w_I = base_I + A_IE x_E + M_II x_I = −reduced + (S + soft) x_I.
        let m = self.ineq.len();
        let mut s = self.s.clone();
        for (r, &i) in self.ineq.iter().enumerate() {
            if let Some(slot) = s.get_mut(r * m + r) {
                *slot += terms.get(i).map_or(0.0, |t| t.soft);
            }
        }
        let pick = |v: &[f64], i: usize| v.get(i).copied().unwrap_or(0.0);
        let rhs: Vec<f64> = reduced.iter().map(|r| -r).collect();
        let sub_terms: Vec<Terms> = self.ineq.iter().filter_map(|&i| terms.get(i).copied()).collect();
        let sub_alone: Vec<f64> = self.ineq.iter().map(|&i| pick(alone, i)).collect();
        let sub_start: Vec<f64> = self.ineq.iter().map(|&i| pick(start, i)).collect();
        let s = sparse::Matrix::of(&s, m).leaning(self.lean(&y));
        let xi = active_set_of(&s, &rhs, (&sub_terms, &sub_alone), (&sub_start, kept), m);
        self.assemble(&y, &xi, &mut x);
        x
    }

    /// The block's change of impulses where its rows' velocities change by `by`: what stops the equality rows and those of the
    /// others that were free when it was last solved; none where those are not known.
    pub(super) fn answer_to(&self, a: &[f64], by: &[f64], kept: &Kept) -> Option<Vec<f64>> {
        let minus: Vec<f64> = by.iter().map(|b| -b).collect();
        let (y, reduced) = self.eliminate(a, by.len(), &minus);
        let mut xi = vec![0.0; self.ineq.len()];
        if !self.ineq.is_empty() {
            let (free, factor) = kept.latest()?;
            let mut part: Vec<f64> = free.iter().map(|&i| reduced.get(i).copied().unwrap_or(0.0)).collect();
            factor.solve(&mut part);
            for (&i, v) in free.iter().zip(part) {
                if let Some(slot) = xi.get_mut(i) {
                    *slot = v;
                }
            }
            kept.lean(free, &self.lean(&y), &mut xi);
        }
        let mut x = vec![0.0; by.len()];
        self.assemble(&y, &xi, &mut x);
        Some(x)
    }

    /// The projection's displacements for the block's active rows: `A y = r` over every equality row and the other
    /// rows in `active` (by place in `ineq`, with `r` and each row's give, `soft`, by place in the block), the rest none;
    /// `false` if not finite.
    pub(crate) fn project(
        &self,
        a: &[f64],
        (r, soft): (&[f64], &[f64]),
        active: &[bool],
        alone: &[f64],
        y_out: &mut [f64],
    ) -> bool {
        let n = r.len();
        let (y, reduced) = self.eliminate(a, n, r);
        let picked: Vec<usize> = (0..self.ineq.len()).filter(|&k| active.get(k).copied().unwrap_or(false)).collect();
        let f = picked.len();
        let mut xi = vec![0.0; self.ineq.len()];
        if f > 0 {
            let m = self.ineq.len();
            let mut sub = vec![0.0; f * f];
            for (rr, &p) in picked.iter().enumerate() {
                for (cc, &q) in picked.iter().enumerate() {
                    let give = |p: usize| self.ineq.get(p).and_then(|&i| soft.get(i)).copied().unwrap_or(0.0);
                    if let Some(slot) = sub.get_mut(rr * f + cc) {
                        *slot = at(&self.s, m, p, q) + if rr == cc { give(p) } else { 0.0 };
                    }
                }
            }
            let mut rhs: Vec<f64> = picked.iter().map(|&p| reduced.get(p).copied().unwrap_or(0.0)).collect();
            let reference: Vec<f64> =
                picked.iter().map(|&p| self.ineq.get(p).and_then(|&i| alone.get(i)).copied().unwrap_or(0.0)).collect();
            let Some(factor) = Factor::factorise(sub, &reference, f) else { return false };
            factor.solve(&mut rhs);
            for (&p, v) in picked.iter().zip(rhs) {
                if let Some(slot) = xi.get_mut(p) {
                    *slot = v;
                }
            }
            let lean = self.lean(&y);
            lean.apply(&picked, &lean.ways(&picked, factor.null_vectors()), &mut xi);
        }
        self.assemble(&y, &xi, y_out);
        true
    }

    /// The block's answer from `A_EE⁺ b_E` (`y`) and the other rows' `x_I`: `x_E = y − A_EE⁺ A_EI x_I`.
    fn assemble(&self, y: &[f64], xi: &[f64], x: &mut [f64]) {
        let mut own = y.to_vec();
        for (col, &v) in self.w.iter().zip(xi).filter(|(_, v)| **v != 0.0) {
            for (slot, c) in own.iter_mut().zip(col) {
                *slot -= c * v;
            }
        }
        for (&e, v) in self.eq.iter().zip(own) {
            if let Some(slot) = x.get_mut(e) {
                *slot = v;
            }
        }
        for (&i, &v) in self.ineq.iter().zip(xi) {
            if let Some(slot) = x.get_mut(i) {
                *slot = v;
            }
        }
    }
}

#[cfg(test)]
mod tests;
