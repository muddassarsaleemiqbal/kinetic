//! The last few rows of numbers a band of the window works with, each written over the oldest: what is taken from a row is
//! still in the processor's nearest memory when the next stage wants it.

use super::sheet::{blocks, row};
use super::wide::LANES;

/// The rows kept.
pub(super) const KEPT: usize = 4;

/// Rows of blocks of cells by their place in the window.
#[derive(Clone, Debug)]
pub(super) struct Ring<T> {
    of: usize,
    rows: Vec<T>,
    /// The cells whose blocks each row kept has filled, a bit each.
    filled: [Vec<u64>; KEPT],
}

impl<T: Copy + Default> Ring<T> {
    /// Rows of `of` blocks, all nought.
    pub(super) fn new(of: usize) -> Self {
        Self { of, rows: vec![T::default(); of * KEPT], filled: Default::default() }
    }

    /// Row `r`.
    #[inline]
    pub(super) fn row(&self, r: usize) -> &[T] {
        row(&self.rows, r % KEPT, self.of)
    }

    /// Row `r` as it was left, to change.
    #[inline]
    pub(super) fn kept(&mut self, r: usize) -> &mut [T] {
        let from = r % KEPT * self.of;
        self.rows.get_mut(from..from + self.of).unwrap_or_default()
    }

    /// Row `r`, to fill the blocks of that have any of the cells `on`: the others are nought.
    #[inline]
    pub(super) fn fresh(&mut self, r: usize, on: &[u64]) -> &mut [T] {
        let from = r % KEPT * self.of;
        let row = self.rows.get_mut(from..from + self.of).unwrap_or_default();
        if let Some(filled) = self.filled.get_mut(r % KEPT) {
            clear(row, filled, on);
            filled.clear();
            filled.extend_from_slice(on);
        }
        row
    }
}

/// Puts the blocks of `row` that have some of the cells `were` and none of the cells `on` back to nought, and the first, which
/// stands for the window's low side.
pub(super) fn clear<T: Copy + Default>(row: &mut [T], were: &[u64], on: &[u64]) {
    if let Some(first) = row.first_mut() {
        *first = T::default();
    }
    for (word, &were) in were.iter().enumerate() {
        let on = on.get(word).copied().unwrap_or(0);
        for i in blocks(&[were]).filter(|i| on >> (i * LANES) & 15 == 0) {
            if let Some(block) = row.get_mut(word * (64 / LANES) + i) {
                *block = T::default();
            }
        }
    }
}
