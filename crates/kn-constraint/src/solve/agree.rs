//! Joint blocks that share a tree and no contact (`docs/decisions.md` §1384).
//!
//! The rows on a tree's light branches are solved apart from those on its trunk ([`crate::block`]), each block on what the ones
//! before it left. Where contacts stand on the tree the blocks take turns with them until all agree ([`Part::sweep`]); where none
//! does they take turns among themselves here. Solved once each, the first was left wrong by all that the others moved: a swimmer's
//! hip by 3.3 rad/s, and a body that is the same left and right came out lopsided.
//!
//! A turn is not a solve: a block whose rows' velocities the others moved answers them on the rows it last left free, off the factor
//! it kept ([`Block::answer_to`]), and only once all stand still is each that moved solved again, which finds the rows that let go or
//! came to bear (§1389).

use super::AGREED;
use crate::block::Block;
use crate::part::Part;
use crate::rows::{Row, row_trees};

/// The most turns taken before the blocks are solved again. Each leaves about the branches' share of their tree's mass of what the
/// one before left: two arms of a seventh each take some 19 from 0.2 m/s.
const TURNS: usize = 32;

/// A turn answers what moved a row by more than this, m/s (rad/s on a joint's coordinate): a thousandth of what counts as agreed,
/// for a turn costs little and a joint held on its stop is to stand.
const STILL: f64 = 1e-3 * AGREED;

/// The most times each block is solved.
const SOLVES: usize = 8;

impl Part<'_> {
    /// Solves the `blocks`, two of which share a tree, until they agree. Returns the most the last solves changed a row's velocity.
    pub(super) fn agree(
        &mut self,
        rows: &mut [Row],
        blocks: &mut [Block],
        (h, mut touched): (f64, Option<&mut [bool]>),
    ) -> f64 {
        let mut left: Vec<Vec<f64>> = vec![Vec::new(); blocks.len()];
        let mut moved = vec![true; blocks.len()];
        let mut changed = 0.0;
        for _ in 0..SOLVES {
            changed = 0.0_f64;
            for ((block, left), moved) in blocks.iter_mut().zip(&mut left).zip(&mut moved) {
                if core::mem::take(moved) || self.strays(rows, block, left).is_some() {
                    let by = self.solve_blocks(rows, core::slice::from_mut(block), h, touched.as_deref_mut());
                    changed = kn_math::det::max(changed, by);
                    *left = self.velocities(rows, block);
                }
            }
            if changed <= AGREED {
                break;
            }
            for _ in 0..TURNS {
                let mut still = true;
                for ((block, left), moved) in blocks.iter().zip(&mut left).zip(&mut moved) {
                    let Some(by) = self.strays(rows, block, left) else { continue };
                    let Some(mut x) = block.answer_to(&by) else { continue };
                    for (x, row) in x.iter_mut().zip(block.rows.iter().filter_map(|&i| rows.get(i))) {
                        *x += row.lambda;
                    }
                    let _ = self.apply_block(rows, block, &x, touched.as_deref_mut());
                    *left = self.velocities(rows, block);
                    (*moved, still) = (true, false);
                }
                if still {
                    break;
                }
            }
        }
        changed
    }

    /// The velocities of the `block`'s rows.
    fn velocities(&mut self, rows: &[Row], block: &Block) -> Vec<f64> {
        block.rows.iter().map(|&i| rows.get(i).map_or(0.0, |r| self.row_velocity(r))).collect()
    }

    /// How far the velocities of the `block`'s rows are from what it `left`; none where all stand within [`STILL`].
    fn strays(&mut self, rows: &[Row], block: &Block, left: &[f64]) -> Option<Vec<f64>> {
        let by: Vec<f64> = self.velocities(rows, block).iter().zip(left).map(|(now, left)| now - left).collect();
        by.iter().any(|b| b.abs() > STILL).then_some(by)
    }

    /// Whether two of the `blocks` have rows on one tree.
    pub(super) fn share_a_tree(&self, rows: &[Row], blocks: &[Block]) -> bool {
        if blocks.iter().filter(|b| !b.rows.is_empty()).nth(1).is_none() {
            return false;
        }
        let mut of = vec![usize::MAX; self.trees.len()];
        blocks.iter().enumerate().any(|(k, b)| {
            b.rows.iter().filter_map(|&i| rows.get(i)).flat_map(|r| row_trees(r).into_iter().flatten()).any(|t| {
                let Some(of) = self.trees.slot(t).and_then(|s| of.get_mut(s)) else { return false };
                let other = *of != usize::MAX && *of != k;
                *of = k;
                other
            })
        })
    }
}
