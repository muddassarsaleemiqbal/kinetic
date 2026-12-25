//! Blocks on one tree answered together.
//!
//! A light branch's rows are a block of their own beside the rest of its tree's (`branch.rs`), and are solved one after the
//! other. What they answer a contact's push with, together, is not the sum of what each would alone: each takes the
//! contact's whole push for its own, and the sum of two such answers can take more from a contact than it gives, a matrix
//! that is no longer positive and on which no sweep settles. A person's arms and trunk answered their feet so with 1e25 N s.
//! So their free rows are factorised as one matrix, with what the blocks give each other in it (decisions §1355).

use super::Block;
use crate::dense::{Factor, at};

/// The rows of a part's blocks as one set, numbered one block after another, by the matrices each was last solved with.
pub(crate) struct Beside<'b> {
    blocks: &'b [Block],
    /// What each gives the others, where the blocks share a tree.
    between: Option<&'b [f64]>,
    /// Each row's block and place there, what is added to its own response, and what that is measured against
    /// (`dense.rs`, [`Factor::new`]).
    rows: Vec<(usize, usize, f64, f64)>,
}

impl<'b> Beside<'b> {
    /// None where what a block adds to its own matrix is not known by its rows: one with compliance across them.
    pub(crate) fn new(blocks: &'b [Block], between: Option<&'b [f64]>) -> Option<Self> {
        let mut rows = Vec::new();
        for (b, block) in blocks.iter().enumerate() {
            let m = block.rows.len();
            let key = block.kept.key().filter(|key| key.len() == 2 * m + 2)?;
            let (alone, added) = key.split_at_checked(m)?;
            let regularise = added.get(m).copied()?;
            for (k, (&alone, &soft)) in alone.iter().zip(added).enumerate() {
                rows.push((b, k, block.entry(k, k).abs() * regularise + soft, alone));
            }
        }
        Some(Self { blocks, between, rows })
    }

    /// What a unit impulse along row `i` gives row `k`, its own compliance with it.
    pub(crate) fn entry(&self, i: usize, k: usize) -> f64 {
        let (Some(&(b, p, more, _)), Some(&(c, q, ..))) = (self.rows.get(i), self.rows.get(k)) else { return 0.0 };
        match self.blocks.get(b).filter(|_| b == c) {
            Some(block) => block.entry(p, q) + if i == k { more } else { 0.0 },
            None => self.between.map_or(0.0, |between| at(between, self.rows.len(), i, k)),
        }
    }
}

/// The free rows of a part's blocks and the factorisation of their one matrix.
pub(crate) struct Joined {
    free: Vec<usize>,
    factor: Factor,
}

impl Joined {
    /// The rows of `beside` free when their blocks were last solved, those that are `in_it`.
    pub(crate) fn new(beside: &Beside, in_it: impl Fn(usize) -> bool) -> Option<Self> {
        let mut free = Vec::new();
        let mut start = 0;
        for block in beside.blocks {
            free.extend(block.free_last()?.into_iter().map(|k| start + k).filter(|&row| in_it(row)));
            start += block.rows.len();
        }
        let f = free.len();
        let mut a = vec![0.0; f * f];
        for (i, &row) in free.iter().enumerate() {
            for (slot, &column) in a.iter_mut().skip(i * f).zip(free.iter().take(i + 1)) {
                *slot = beside.entry(row, column);
            }
        }
        let reference: Vec<f64> = free.iter().filter_map(|&row| beside.rows.get(row).map(|r| r.3)).collect();
        Some(Self { free, factor: Factor::new(&a, &reference, f)? })
    }

    /// The rows' change of impulses where their velocities change by `by`, as long as the same stay free.
    pub(crate) fn answer_to(&self, by: &[f64]) -> Vec<f64> {
        super::answer(&self.free, |rhs| self.factor.solve(rhs), by)
    }
}
