//! A block's free rows factorised once for each set of them, and kept for the substep's next solves.
//!
//! A block is solved once a turn between it and the contacts of its trees (`Part::sweep`), five turns a pass in a frame
//! of people and machines on their feet and tyres, and again for its friction's caps. Its matrix is the same each time
//! and, after the first, nearly always its free rows too: each solve factorised them anew, `O(n³)`, to substitute one
//! right-hand side, `O(n²)` (decisions §1354).

use std::sync::OnceLock;

use super::super::dense::Factor;
use super::Stood;
use super::lean::{Lean, Way};

/// The most sets kept for one matrix: a pass goes between two or three.
const SETS: usize = 4;
/// The most matrices kept: the biased and the relaxing pass have each its own, by the rows' softness.
const MATRICES: usize = 3;
/// The rows up to which a factorisation is kept: past them a block has solves of its own. One that drops rows is kept
/// whatever its size, for the ways its answers lean (`lean.rs`).
const MOST: usize = 256;

/// The factorisations of one matrix, by the rows free in it, the latest first.
#[derive(Debug, Default)]
struct Matrix {
    /// What was added to the block's own matrix, and what its pivots are measured against.
    key: Vec<f64>,
    sets: Vec<Set>,
}

/// One set of free rows, factorised.
#[derive(Debug)]
struct Set {
    free: Vec<usize>,
    factor: Factor,
    /// What a reduction's answers are leaned by, found when first asked for ([`Lean::ways`]).
    ways: OnceLock<Vec<Way>>,
}

/// A block's factorisations, its latest matrix first, and where its rows stood when it last settled.
#[derive(Debug, Default)]
pub struct Kept {
    matrices: Vec<Matrix>,
    /// Each row's place in the last answer that settled.
    stood: Vec<Stood>,
}

impl Clone for Kept {
    /// Nothing: a block is copied to be projected by its parts (`Part::project_blocks`), which solves none of these.
    fn clone(&self) -> Self {
        Self::default()
    }
}

/// Puts the entry of `list` that is `same` first, and says whether there was one.
fn first<T>(list: &mut [T], same: impl Fn(&T) -> bool) -> bool {
    let place = list.iter().position(same);
    if let Some(front) = place.and_then(|k| list.get_mut(..=k)) {
        front.rotate_right(1);
    }
    place.is_some()
}

impl Kept {
    /// The solves from here on are of the block's matrix with `key`: all that tells it from the block's others.
    pub(super) fn take_up(&mut self, key: Vec<f64>) {
        if !first(&mut self.matrices, |m| m.key == key) {
            self.matrices.truncate(MATRICES - 1);
            self.matrices.insert(0, Matrix { key, sets: Vec::new() });
        }
    }

    /// Solves the rows `free` of the `n × n` matrix `m`, the one taken up, for `rhs` in place, as `solve_symmetric` solves
    /// them alone, to the last bit, each measured against `reference`. False if they are not finite.
    pub(super) fn solve(
        &mut self,
        (m, n): (&[f64], usize),
        (free, reference): (&[usize], &[f64]),
        rhs: &mut [f64],
    ) -> bool {
        if self.matrices.is_empty() {
            self.matrices.push(Matrix::default());
        }
        let Some(Matrix { sets, .. }) = self.matrices.first_mut() else { return false };
        if first(sets, |s| s.free == free) {
            if let Some(set) = sets.first() {
                set.factor.solve(rhs);
            }
            return true;
        }
        let f = free.len();
        let mut sub = Vec::with_capacity(f * f);
        for &i in free {
            let row = m.get(i * n..(i + 1) * n).unwrap_or(&[]);
            sub.extend(free.iter().map(|&k| row.get(k).copied().unwrap_or(0.0)));
        }
        let Some(factor) = Factor::factorise(sub, reference, f) else { return false };
        factor.solve(rhs);
        if f <= MOST || factor.drops() {
            sets.truncate(SETS - 1);
            sets.insert(0, Set { free: free.to_vec(), factor, ways: OnceLock::new() });
        }
        true
    }
}

impl Kept {
    /// Where the rows stood when the block last settled, if it had `n` of them.
    pub(super) fn stood(&self, n: usize) -> Option<&[Stood]> {
        Some(self.stood.as_slice()).filter(|s| s.len() == n)
    }

    /// The block settled with its rows at `stood`.
    pub(super) fn settled(&mut self, stood: Vec<Stood>) {
        self.stood = stood;
    }

    /// What tells the matrix last taken up from the block's others (`Part::block_answer`).
    pub(super) fn key(&self) -> Option<&[f64]> {
        self.matrices.first().map(|m| m.key.as_slice())
    }

    /// The rows that were free when the block was last solved, and their factorisation, if that is kept.
    pub(super) fn latest(&self) -> Option<(&[usize], &Factor)> {
        self.matrices.first()?.sets.first().map(|s| (s.free.as_slice(), &s.factor))
    }

    /// Leans the answer `x` of a reduction's rows, `free` just solved for, to its block's least (`lean.rs`).
    pub(super) fn lean(&self, free: &[usize], lean: &Lean<'_>, x: &mut [f64]) {
        let Some(set) = self.matrices.first().and_then(|m| m.sets.first()).filter(|s| s.free == free) else { return };
        let ways = set.ways.get_or_init(|| lean.ways(free, set.factor.null_vectors()));
        lean.apply(free, ways, x);
    }
}

#[cfg(test)]
mod tests {
    use super::super::super::dense::{at, solve_symmetric};
    use super::super::{Terms, active_set};
    use super::Kept;

    /// A set solved from the kept factorisation answers to the last bit as one factorised anew, by its own matrix, and
    /// each matrix taken up again finds its own.
    #[test]
    fn a_kept_set_answers_as_a_new_one() {
        let n = 12;
        let matrix = |stiff: f64| -> Vec<f64> {
            let entry = |i: usize, j: usize| {
                if i == j { 4.0 + stiff } else { 1.0 / f64::from(u32::try_from(1 + i + j).unwrap()) }
            };
            (0..n * n).map(|k| entry(k / n, k % n)).collect()
        };
        let mut kept = Kept::default();
        let sets: [Vec<usize>; 2] = [(0..n).collect(), vec![1, 2, 4, 5, 7, 8, 11]];
        for (turn, stiff) in [(0.0, 0.0), (1.0, 1.0), (2.0, 0.0), (3.0, 1.0), (4.0, 0.0)] {
            let m = matrix(stiff);
            kept.take_up(vec![stiff; n]);
            for free in &sets {
                let f = free.len();
                let rhs: Vec<f64> = (0..12_u32).take(f).map(|i| f64::from(i * 7 % 5) - turn).collect();
                let (mut a, mut b) = (rhs.clone(), rhs);
                assert!(kept.solve((&m, n), (free, &vec![5.0; f]), &mut a));
                let mut sub: Vec<f64> = free
                    .iter()
                    .flat_map(|&i| free.iter().map(move |&k| (i, k)))
                    .map(|(i, k)| at(&m, n, i, k))
                    .collect();
                assert!(solve_symmetric(&mut sub, &mut b, &vec![5.0; f], f));
                assert_eq!(a, b);
            }
        }
        assert_eq!(kept.matrices.iter().map(|m| m.sets.len()).collect::<Vec<_>>(), [2, 2]);
    }

    /// Rows that slipped at half their most start the next solve at the whole of it, and it settles on its first set: by
    /// their impulses alone they were taken to hold.
    #[test]
    fn rows_that_slipped_start_at_the_bounds_they_have_now() {
        let n = 5;
        let m: Vec<f64> = (0..n * n).map(|k| if k / n == k % n { 2.0 } else { 0.5 }).collect();
        // The first row is an equality, and each of the others slips.
        let base = [1.0, -40.0, 50.0, -60.0, 45.0];
        let terms = |most: f64| -> Vec<Terms> {
            let of = |i: usize| if i == 0 { f64::INFINITY } else { most };
            (0..n).map(|i| Terms { r: base[i], lo: -of(i), hi: of(i), soft: 0.0 }).collect()
        };
        let alone = [2.0; 5];
        let mut kept = Kept::default();
        let half = active_set(&m, &base, (&terms(1.0), &alone), (&[0.0; 5], &mut kept), n);
        assert_eq!(&half[1..], [1.0, -1.0, 1.0, -1.0]);
        kept.take_up(vec![1.0]);
        let whole = active_set(&m, &base, (&terms(2.0), &alone), (&half, &mut kept), n);
        assert_eq!(&whole[1..], [2.0, -2.0, 2.0, -2.0]);
        assert_eq!(kept.matrices.first().map(|m| m.sets.len()), Some(1));
        let row: f64 = 1.0 + (0..n).map(|k| m[k] * whole[k]).sum::<f64>();
        assert!(row.abs() < 1e-12, "{whole:?}");
    }
}
