//! The least answer of a block whose rows depend on one another across its reduction, found on the reduction.
//!
//! A block's answer is the least of those that move its bodies alike (`dense.rs`, `solve_symmetric`): what its rows could
//! hold against one another is shared as equally stiff parts share it. On the reduction (`reduce.rs`) the equality rows'
//! impulses follow from the others', `x_E = y − W x_I`, `W = A_EE⁺ A_EI`, and a null direction `δ` of the Schur complement
//! `S` is the block's `(−W δ, δ)`. So the block's least answer is the one of `S`'s answers `x_I + Δ c` that is least in
//!
//! ```text
//! |x_I|² + |y − W x_I|²,   whose slope along δ is   δᵀ (G x_I − Wᵀ y),   G = 1 + Wᵀ W,
//! ```
//!
//! and with the null directions `Δ` made orthonormal in `G` it is `x_I − Δ Δᵀ (G x_I − Wᵀ y)`, at once (a least-squares
//! problem over a null space: Golub & Van Loan, *Matrix Computations*, 4th ed., section 5.5.1 and, for the metric, 6.1.1).
//! The least answer on `S` alone took `|x_I|²` for all of it, and gave a coupling between two shafts half as much again;
//! such a block was solved whole for it, a lorry's drive line and suspension 121 rows at a time where 68 decide (decisions
//! §1441).

use crate::dense::dot;

/// What a reduction's answers are weighed by, for one right-hand side.
#[derive(Debug)]
pub(super) struct Lean<'a> {
    /// `W`, a column for each row of the reduction, a value for each equality row.
    pub(super) w: &'a [Vec<f64>],
    /// The equality rows' own answer.
    pub(super) y: &'a [f64],
}

/// One direction the free rows may lean along without moving a body, its length 1 in `G`.
#[derive(Debug)]
pub(super) struct Way {
    /// How far it moves each free row, by its place among them.
    moves: Vec<f64>,
    /// `W` times it: how far it moves each equality row the other way.
    others: Vec<f64>,
    /// `G` times it, a value for each row of the reduction.
    slope: Vec<f64>,
}

impl Lean<'_> {
    /// The null directions `nulls` of the rows `free` of `S`, made orthonormal in `G`.
    ///
    /// Given orthonormal in the common sense, they stay well apart: `G` is no less than 1, so what is left of one with the
    /// others' parts taken out is no shorter than 1.
    pub(super) fn ways(&self, free: &[usize], nulls: Vec<Vec<f64>>) -> Vec<Way> {
        let along = |slope: &[f64], v: &[f64]| -> f64 {
            free.iter().zip(v).map(|(&i, v)| slope.get(i).copied().unwrap_or(0.0) * v).sum()
        };
        let mut out: Vec<Way> = Vec::with_capacity(nulls.len());
        for mut moves in nulls {
            for way in &out {
                let part = along(&way.slope, &moves);
                for (a, b) in moves.iter_mut().zip(&way.moves) {
                    *a -= part * b;
                }
            }
            let mut others = vec![0.0; self.y.len()];
            for (col, &v) in free.iter().filter_map(|&i| self.w.get(i)).zip(&moves) {
                for (o, c) in others.iter_mut().zip(col) {
                    *o += c * v;
                }
            }
            let mut slope: Vec<f64> = self.w.iter().map(|col| dot(col, &others)).collect();
            for (&i, &v) in free.iter().zip(&moves) {
                if let Some(slot) = slope.get_mut(i) {
                    *slot += v;
                }
            }
            let length = kn_math::det::sqrt(along(&slope, &moves));
            if length > 0.0 && length.is_finite() {
                for v in moves.iter_mut().chain(&mut others).chain(&mut slope) {
                    *v /= length;
                }
                out.push(Way { moves, others, slope });
            }
        }
        out
    }

    /// Takes from the reduction's answer `x`, a value for each of its rows, what makes the block's longer than it need be.
    pub(super) fn apply(&self, free: &[usize], ways: &[Way], x: &mut [f64]) {
        for way in ways {
            let part = dot(&way.slope, x) - dot(&way.others, self.y);
            for (&i, v) in free.iter().zip(&way.moves) {
                if let Some(slot) = x.get_mut(i) {
                    *slot -= part * v;
                }
            }
        }
    }
}
