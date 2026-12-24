//! The joints' answer taken out of the contacts' matrix ([`super`]).
//!
//! It holds as long as the same rows stay free in the blocks. A drive at the edge of its strength or a stop that is just
//! met is free after one turn and not after the next, and each set of free rows then reckons its way back to the other.
//! So a row that two turns of a pass left differently is not taken out with the rest but swept with the contacts, its
//! impulse between its bounds: which side it ends on is then found with them, as the one linear complementarity problem
//! that they are together (Cottle, Pang and Stone, *The Linear Complementarity Problem*, 2009, section 2.3, on principal
//! pivoting; decisions §1355).

use kn_math::det::max;

use super::{Free, Near, Point, What};
use crate::block::{Beside, Block, Joined};
use crate::dense::dot;
use crate::part::Part;
use crate::rows::Row;
use crate::view::View;

/// The least share of its own response that the joints' answer may leave a contact row. What they hold faster than this is
/// moved by next to nothing, and what it would take to move it is no answer: a boom on its beam, its cylinder's seal stuck,
/// was pushed ever harder until the seal slipped, and the seal found itself stuck again (`kn-physics`, `tests/branches.rs`).
/// A block that would leave a contact less is not taken out of the matrix, and is solved in turns with the contacts, each
/// against the other's last answer.
pub(super) const LEFT: f64 = 1e-5;

/// A row whose response is below this share of the largest of its part's is held by its trees' own joints already, and what is
/// left of it is rounding.
const NOTHING: f64 = 1e-9;

/// The most rows of blocks swept with the contacts.
const LOOSE: usize = 24;

/// The rows free in each of `blocks` when it was last solved.
pub(super) fn free_in(blocks: &[Block]) -> Free {
    blocks.iter().map(|b| b.free_last().unwrap_or_default()).collect()
}

/// `a`, a matrix of `n` rows, less what others take back by their `answer` to a change of their velocities, where a unit
/// impulse along row `k` gives them `given(k)`. None where the answer is not known, or leaves a row next to nothing of what it
/// has `alone` to move by ([`LEFT`]).
fn taken_out<'g>(
    a: &[f64],
    (alone, n): (&[f64], usize),
    given: impl Fn(usize) -> &'g [f64],
    answer: impl Fn(&[f64]) -> Option<Vec<f64>>,
) -> Option<Vec<f64>> {
    let own = |m: &[f64], k: usize| m.get(k * n + k).copied().unwrap_or(0.0);
    let mut with = a.to_vec();
    for (c, row) in with.chunks_exact_mut(n).enumerate() {
        let by = given(c);
        if by.iter().all(|v| *v == 0.0) {
            continue;
        }
        let answer = answer(by)?;
        for (d, slot) in row.iter_mut().enumerate() {
            *slot += dot(&answer, given(d).get(..answer.len()).unwrap_or(&[]));
        }
    }
    let most = (0..n).fold(0.0, |most, k| max(most, own(alone, k)));
    let left = |k: usize| own(alone, k) <= NOTHING * most || own(&with, k) >= LEFT * own(alone, k);
    (0..n).all(left).then_some(with)
}

/// The rows, numbered over the blocks (of `sizes` rows), that some of `seen` have free and others not, in order; none where
/// they are too many.
fn undecided(seen: &[Free], sizes: impl Iterator<Item = usize>) -> Vec<usize> {
    let mut start = 0;
    let mut loose = Vec::new();
    for (b, size) in sizes.enumerate() {
        let mut times = vec![0_usize; size];
        for k in seen.iter().filter_map(|free| free.get(b)).flatten() {
            if let Some(times) = times.get_mut(*k) {
                *times += 1;
            }
        }
        loose.extend((0..size).zip(times).filter(|(_, times)| (1..seen.len()).contains(times)).map(|(k, _)| start + k));
        start += size;
    }
    if loose.len() > LOOSE { Vec::new() } else { loose }
}

impl Near {
    /// Whether the blocks' rows that were `free` are so now, the loose ones aside.
    pub(super) fn same(&self, free: &Free, blocks: &[Block]) -> bool {
        let mut start = 0;
        free_in(blocks).iter().zip(free).zip(blocks).all(|((now, then), block)| {
            let from = start;
            start += block.rows.len();
            let firm = |k: &&usize| !self.loose.contains(&(from + **k));
            now.iter().filter(firm).eq(then.iter().filter(firm))
        })
    }

    /// The contacts' matrix with each block's answer taken out of it alone, the largest first; one that shares a tree with a
    /// larger is left in it, to be solved in turns.
    fn one_by_one(&self, blocks: &[Block]) -> Vec<f64> {
        let mut order: Vec<(usize, &Block)> = blocks
            .iter()
            .scan(0, |start, block| {
                let from = *start;
                *start += block.rows.len();
                Some((from, block))
            })
            .collect();
        order.sort_by_key(|(_, block)| std::cmp::Reverse(block.rows.len()));
        let (alone, n, beside) = (&self.among.block.a, self.among.block.rows.len(), self.among.beside);
        let mut a = alone.clone();
        let mut trees: Vec<usize> = Vec::new();
        for (from, block) in order {
            if block.spans.iter().any(|(tree, _)| trees.contains(tree)) {
                continue;
            }
            let given = |c: usize| self.among.across.get(c * beside + from..(c + 1) * beside).unwrap_or(&[]);
            let answer = |by: &[f64]| block.answer_to(by.get(..block.rows.len())?);
            if let Some(with) = taken_out(&a, (alone, n), given, answer) {
                a = with;
                trees.extend(block.spans.iter().map(|(tree, _)| *tree));
            }
        }
        a
    }

    /// The matrix of the contacts and the rows `loose` of the blocks, with the answer of the blocks' other free rows taken out
    /// of it at once.
    fn all_at_once(&self, blocks: &[Block], loose: &[usize]) -> Option<Vec<f64>> {
        let beside = Beside::new(blocks, self.among.between.as_deref())?;
        let (contacts, others) = (self.among.block.rows.len(), self.among.beside);
        let n = contacts + loose.len();
        let mut given = self.among.across.clone();
        for &l in loose {
            given.extend((0..others).map(|i| beside.entry(i, l)));
        }
        let given = |c: usize| given.get(c * others..(c + 1) * others).unwrap_or(&[]);
        let mut alone = vec![0.0; n * n];
        for (i, row) in alone.chunks_exact_mut(n).enumerate() {
            for (k, slot) in row.iter_mut().enumerate() {
                let (first, second) = if i < k { (i, k) } else { (k, i) };
                *slot = match second.checked_sub(contacts).and_then(|l| loose.get(l)) {
                    None => self.among.block.a.get(i * contacts + k),
                    Some(&l) => given(first).get(l),
                }
                .copied()
                .unwrap_or(0.0);
            }
        }
        let joined = Joined::new(&beside, |row| !loose.contains(&row))?;
        taken_out(&alone, (&alone, n), given, |by| Some(joined.answer_to(by)))
    }
}

impl Part<'_> {
    /// Takes the answer of `blocks` out of the contacts' matrix, their rows free as they last were, where that is not done
    /// already, and puts the rows that were let go or caught in the pass among the contacts.
    pub(in crate::solve) fn answer_near(&mut self, rows: &[Row], near: &mut Near, blocks: &[Block], relaxing: bool) {
        let free = free_in(blocks);
        if near.among.beside == 0 {
            return;
        }
        if !near.seen.contains(&free) {
            near.seen.push(free.clone());
        }
        let loose = undecided(&near.seen, blocks.iter().map(|b| b.rows.len()));
        if near.refused.iter().any(|(f, l)| *f == free && *l == loose) {
            (near.answered, near.free) = (None, None);
            near.contacts_alone();
            return;
        }
        if near.free.as_ref() != Some(&free) || near.loose != loose {
            near.contacts_alone();
            let mut answered = None;
            if !loose.is_empty() {
                answered = near.all_at_once(blocks, &loose);
                if answered.is_some() {
                    near.loose = loose;
                }
            }
            if answered.is_none() && near.shared() {
                answered = near.all_at_once(blocks, &[]);
            }
            near.answered = Some(answered.unwrap_or_else(|| near.one_by_one(blocks)));
            near.free = Some(free);
        }
        self.place_loose(rows, near, blocks, relaxing);
    }

    /// Reads where the loose rows stand, each a point after the contacts'.
    fn place_loose(&mut self, rows: &[Row], near: &mut Near, blocks: &[Block], relaxing: bool) {
        let (h, contacts) = (self.substep(), near.among.block.rows.len());
        let mut start = 0;
        for block in blocks {
            let its = start..start + block.rows.len();
            start = its.end;
            if !near.loose.iter().any(|l| its.contains(l)) {
                continue;
            }
            let terms = self.block_terms(rows, block, h, relaxing);
            for (k, &l) in near.loose.iter().enumerate().filter(|(_, l)| its.contains(l)) {
                let place = l - its.start;
                let row = block.rows.get(place).and_then(|&r| rows.get(r));
                let (Some(t), Some(row)) = (terms.get(place), row) else { continue };
                let n = contacts + near.loose.len();
                let gives = near.matrix().get((contacts + k) * (n + 1)).copied().unwrap_or(0.0);
                let mass = if gives > 0.0 { 1.0 / gives } else { 0.0 };
                near.points.push(Point {
                    what: What::Loose { lo: t.lo, hi: t.hi },
                    lambda: row.lambda,
                    mass,
                    moved: false,
                });
                near.v.push(t.r + t.soft * row.lambda);
                near.pushed.push(0.0);
            }
        }
    }
}
