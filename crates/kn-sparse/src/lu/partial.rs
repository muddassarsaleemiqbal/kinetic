//! Which rows a factorisation of a matrix must do again when it differs from the one last factorised in a few entries.

use super::Lu;
use crate::Scalar;

/// What is known of the matrix as stamped against the one last factorised.
#[derive(Clone, Debug, Default)]
pub(super) struct Partial {
    /// Whether the two are the same but in `rows` (positions), as [`Lu::revise`] was told.
    pub(super) known: bool,
    rows: Vec<usize>,
    /// The rows the factorisation being made does again.
    pub(super) again: Vec<bool>,
}

impl<S: Scalar> Lu<S> {
    /// To be called once the matrix is as it was last factorised and will be changed by [`Lu::rewrite`] alone: the next
    /// factorisation then looks at the rows so changed and no others, where it otherwise compares every row.
    pub fn revise(&mut self) {
        self.partial.known = true;
        self.partial.rows.clear();
    }

    /// The entry stored at `slot` (from [`Lu::slot`]) set to `v`.
    pub fn rewrite(&mut self, slot: usize, v: S) {
        let Some(x) = self.vals.get_mut(slot) else { return };
        if x.parts().map(f64::to_bits) == v.parts().map(f64::to_bits) {
            return;
        }
        *x = v;
        if self.partial.known {
            self.partial.rows.push(self.row_start.partition_point(|&s| s <= slot).saturating_sub(1));
        }
    }

    /// Marks the rows the factorisation of the present stamp must do again, and sets their factors to the matrix's
    /// values: every row if there are no factors to keep. `false` if there are none.
    pub(super) fn mark_again(&mut self) -> bool {
        let mut p = core::mem::take(&mut self.partial);
        let none = self.factors.is_empty();
        p.again.clear();
        p.again.resize(self.len(), none);
        let mut any = none;
        if none {
            self.of.clone_from(&self.vals);
            self.factors.clone_from(&self.vals);
        } else if p.known {
            for &row in &p.rows {
                let mut at = Some(row);
                while let Some(k) = at.filter(|&k| p.again.get(k) == Some(&false)) {
                    any = true;
                    self.take_row(k);
                    if let Some(mark) = p.again.get_mut(k) {
                        *mark = true;
                    }
                    at = self.parent(k);
                }
            }
        } else {
            for k in 0..self.len() {
                let r = self.range(k);
                if p.again.get(k) == Some(&false) && self.of.get(r.0..r.1) == self.vals.get(r.0..r.1) {
                    continue;
                }
                any = true;
                self.take_row(k);
                for k in [Some(k), self.parent(k)].into_iter().flatten() {
                    if let Some(mark) = p.again.get_mut(k) {
                        *mark = true;
                    }
                }
            }
        }
        p.known = false;
        p.rows.clear();
        self.partial = p;
        any
    }

    /// Row `k` of the matrix as stamped, taken into the one being factorised and into the factors.
    fn take_row(&mut self, k: usize) {
        let (s, e) = self.range(k);
        if let (Some(new), Some(of), Some(f)) = (self.vals.get(s..e), self.of.get_mut(s..e), self.factors.get_mut(s..e))
        {
            of.copy_from_slice(new);
            f.copy_from_slice(new);
        }
    }
}
