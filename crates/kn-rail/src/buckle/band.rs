//! The balance of a step's forces as a banded matrix: what each unknown is off by, and how each one's force changes with those within two
//! sleepers of it.

/// How far below its diagonal the matrix reaches: two sleepers of three unknowns.
const REACH: usize = 6;

/// A symmetric matrix, each row's part up to its diagonal, and its right side.
pub(super) struct Band {
    rows: Vec<[f64; REACH + 1]>,
    off: Vec<f64>,
    held: Vec<bool>,
}

impl Band {
    pub(super) fn new(unknowns: usize) -> Self {
        Self { rows: vec![[0.0; REACH + 1]; unknowns], off: vec![0.0; unknowns], held: vec![false; unknowns] }
    }

    /// Adds `force` to what unknown `j` is off by.
    pub(super) fn push(&mut self, j: usize, force: f64) {
        if let Some(slot) = self.off.get_mut(j) {
            *slot += force;
        }
    }

    /// Adds `by` where row `j` meets column `k`, no further on.
    pub(super) fn add(&mut self, j: usize, k: usize, by: f64) {
        if let Some(slot) = self.rows.get_mut(j).and_then(|row| row.get_mut((REACH + k).checked_sub(j)?)) {
            *slot += by;
        }
    }

    /// A spring between two unknowns, the first before the second.
    pub(super) fn spring(&mut self, (a, b): (usize, usize), stiff: f64) {
        self.add(a, a, stiff);
        self.add(b, b, stiff);
        self.add(b, a, -stiff);
    }

    /// What each unknown is off by, a held one by nothing.
    pub(super) fn off(&mut self) -> &[f64] {
        for (off, held) in self.off.iter_mut().zip(&self.held) {
            if *held {
                *off = 0.0;
            }
        }
        &self.off
    }

    /// How hard what they are off by pushes along `way`.
    pub(super) fn along(&mut self, way: &[f64]) -> f64 {
        self.off().iter().zip(way).map(|(r, d)| r * d).sum()
    }

    /// Unknown `j` does not move.
    pub(super) fn hold(&mut self, j: usize) {
        if let Some(held) = self.held.get_mut(j) {
            *held = true;
        }
    }

    /// The changes that put every force right (`L D Lᵀ`, no row changed for another: the track's mass over a short step outweighs any push).
    pub(super) fn solve(mut self) -> Vec<f64> {
        for j in 0..self.rows.len() {
            self.fix(j);
        }
        let n = self.rows.len();
        let at = |rows: &[[f64; REACH + 1]], j: usize, k: usize| {
            rows.get(j).and_then(|r| r.get(REACH + k - j)).copied().unwrap_or(0.0)
        };
        for j in 0..n {
            let first = j.saturating_sub(REACH);
            for k in first..=j {
                let sum: f64 = (first.max(k.saturating_sub(REACH))..k)
                    .map(|m| at(&self.rows, j, m) * at(&self.rows, k, m) * at(&self.rows, m, m))
                    .sum();
                let left = at(&self.rows, j, k) - sum;
                let value = if k == j { left } else { left / at(&self.rows, k, k) };
                if let Some(slot) = self.rows.get_mut(j).and_then(|r| r.get_mut(REACH + k - j)) {
                    *slot = value;
                }
            }
        }
        let mut x = core::mem::take(&mut self.off);
        for j in 0..n {
            let sum: f64 =
                (j.saturating_sub(REACH)..j).map(|k| at(&self.rows, j, k) * x.get(k).copied().unwrap_or(0.0)).sum();
            if let Some(slot) = x.get_mut(j) {
                *slot -= sum;
            }
        }
        for j in 0..n {
            if let Some(slot) = x.get_mut(j) {
                *slot /= at(&self.rows, j, j);
            }
        }
        for j in (0..n).rev() {
            let done = x.get(j).copied().unwrap_or(0.0);
            for k in j.saturating_sub(REACH)..j {
                if let Some(slot) = x.get_mut(k) {
                    *slot -= at(&self.rows, j, k) * done;
                }
            }
        }
        x
    }

    /// Takes a held unknown out of the balance.
    fn fix(&mut self, j: usize) {
        let held = |held: &[bool], j: usize| held.get(j).copied().unwrap_or(false);
        let own = held(&self.held, j);
        if let Some(row) = self.rows.get_mut(j) {
            for (i, slot) in row.iter_mut().enumerate() {
                let other = (j + i).checked_sub(REACH);
                if i == REACH && own {
                    *slot = 1.0;
                } else if i < REACH && (own || other.is_some_and(|k| held(&self.held, k))) {
                    *slot = 0.0;
                }
            }
        }
        if let (true, Some(off)) = (own, self.off.get_mut(j)) {
            *off = 0.0;
        }
    }
}
