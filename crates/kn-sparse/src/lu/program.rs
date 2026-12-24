//! The elimination recorded once for a pattern, and replayed on the factors' storage at each numeric factorisation.
//!
//! `Lu::factor_with` gathers each row into a work vector, eliminates it by the rows before it and scatters it back,
//! finding each update's place in the row as it goes. For a fixed pattern those places never change, so they are
//! recorded once, as a list of operations: for each entry left of a row's diagonal, its slot and its pivot row, and
//! for each multiply-subtract, the slot it updates and the slot of the pivot row's upper part it reads. Replaying the
//! list does the same multiplies and subtractions in the same order on the same values, so the factors are the same
//! bit for bit, without the gathers, the scatters or the lookups between them. The compiled elimination of the
//! network-solvers report (its item 5), whose bench measured 2.3 to 2.6 times on network matrices with factors
//! identical bit for bit (the crate audit of 2026-12-11, `faer-bench`).
//!
//! A list costs eight bytes a multiply-subtract, so a pattern whose elimination has more than [`LARGEST`] of them (a
//! meshy network of tens of thousands of nodes) keeps the gathering factorisation, whose long rows already amortise
//! their bookkeeping.

use super::{Lu, SolveError};
use crate::Scalar;

/// The most multiply-subtracts a recorded elimination may hold: 16 MB of operations.
const LARGEST: usize = 2_000_000;

/// A pattern's recorded elimination.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(super) struct Program {
    /// Each row's entries of `lower`: `rows[i]..rows[i + 1]`.
    rows: Vec<u32>,
    /// Each entry left of a diagonal: its slot, its pivot row, and the end of its updates in `updates`.
    lower: Vec<(u32, u32, u32)>,
    /// Each multiply-subtract: the slot it updates (in the row being eliminated) and the slot it reads (in the pivot
    /// row's upper part).
    updates: Vec<(u32, u32)>,
    /// Each row's diagonal slot.
    diag: Vec<u32>,
}

/// Whether a pattern's elimination is recorded.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(super) enum Recorded {
    /// Not yet looked at.
    #[default]
    Unknown,
    Yes(Program),
    /// Too long to keep, or its slots do not fit in 32 bits.
    No,
}

impl<S: Scalar> Lu<S> {
    /// The elimination's multiply-subtracts.
    fn updates(&self) -> usize {
        (0..self.len())
            .map(|i| {
                let (s, _) = self.range(i);
                let d = self.diag.get(i).copied().unwrap_or(s);
                self.cols.get(s..d).unwrap_or(&[]).iter().map(|&k| self.upper_len(k)).sum::<usize>()
            })
            .sum()
    }

    /// The length of row `k`'s upper part, right of its diagonal.
    fn upper_len(&self, k: usize) -> usize {
        let (_, e) = self.range(k);
        e.saturating_sub(self.diag.get(k).map_or(e, |&d| d + 1))
    }

    /// The pattern's elimination recorded, or `None` if it is longer than [`LARGEST`] or a slot passes 32 bits.
    pub(super) fn record(&self) -> Option<Program> {
        if self.updates() > LARGEST || u32::try_from(self.cols.len()).is_err() {
            return None;
        }
        let at = |x: usize| u32::try_from(x).ok();
        let mut p = Program { rows: vec![0], ..Program::default() };
        // The slot of each column in the row being recorded.
        let mut slot = vec![u32::MAX; self.len()];
        for i in 0..self.len() {
            let (s, e) = self.range(i);
            let d = self.diag.get(i).copied().unwrap_or(s);
            for (q, &c) in self.cols.get(s..e)?.iter().enumerate() {
                *slot.get_mut(c)? = at(s + q)?;
            }
            for (q, &k) in self.cols.get(s..d)?.iter().enumerate() {
                let (_, e_k) = self.range(k);
                let upper = self.diag.get(k)? + 1..e_k;
                for (r, &j) in self.cols.get(upper.clone())?.iter().enumerate() {
                    p.updates.push((*slot.get(j)?, at(upper.start + r)?));
                }
                p.lower.push((at(s + q)?, at(k)?, at(p.updates.len())?));
            }
            for &c in self.cols.get(s..e)? {
                *slot.get_mut(c)? = u32::MAX;
            }
            p.rows.push(at(p.lower.len())?);
            p.diag.push(at(d)?);
        }
        Some(p)
    }
}

impl Program {
    /// Replays the elimination of the rows marked in `again` on `factors` (holding the matrix's values there, and the
    /// other rows' factors), writing each one's inverted pivot.
    ///
    /// # Errors
    ///
    /// [`SolveError::Singular`] on a zero, non-finite or overflowing pivot.
    pub(super) fn run<S: Scalar>(
        &self,
        factors: &mut [S],
        inverse: &mut [S],
        again: &[bool],
    ) -> Result<(), SolveError> {
        let get = |f: &[S], x: u32| usize::try_from(x).ok().and_then(|x| f.get(x)).copied().unwrap_or(S::ZERO);
        let mut done = 0;
        for (i, (rows, &d)) in self.rows.windows(2).zip(&self.diag).enumerate() {
            let (a, b) = (rows.first().copied().unwrap_or(0), rows.get(1).copied().unwrap_or(0));
            let lower = usize::try_from(a).ok().zip(usize::try_from(b).ok()).and_then(|(a, b)| self.lower.get(a..b));
            let lower = lower.unwrap_or(&[]);
            if !again.get(i).copied().unwrap_or(true) {
                done = lower.last().and_then(|&(_, _, end)| usize::try_from(end).ok()).unwrap_or(done);
                continue;
            }
            for &(entry, k, end) in lower {
                let l = get(factors, entry) * get(inverse, k);
                if let Some(x) = usize::try_from(entry).ok().and_then(|e| factors.get_mut(e)) {
                    *x = l;
                }
                let end = usize::try_from(end).unwrap_or(done);
                for &(target, source) in self.updates.get(done..end).unwrap_or(&[]) {
                    let u = get(factors, source);
                    if let Some(x) = usize::try_from(target).ok().and_then(|t| factors.get_mut(t)) {
                        *x -= l * u;
                    }
                }
                done = end;
            }
            let pivot = get(factors, d);
            let inv = S::ONE / pivot;
            if pivot.magnitude() == 0.0 || !pivot.finite() || !inv.finite() {
                return Err(SolveError::Singular);
            }
            if let Some(v) = inverse.get_mut(i) {
                *v = inv;
            }
        }
        Ok(())
    }
}
