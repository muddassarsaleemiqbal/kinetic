//! Large blocks, whose rows mostly do not meet: the matrix read row by row over the entries that are not zero, and its
//! `L D Lᵀ` factorised over those alone.
//!
//! A block grows by what joins machines, not by the machines: 32 groups of ten cylinders with a pump each on one shaft
//! are 704 rows, of which only the pumps' meet other groups'. Dense, its factorisation is `n³/3` and every look at it
//! `n²`; over its entries it is what the groups cost one by one (George and Liu, "The evolution of the minimum degree
//! ordering algorithm", *SIAM Review* 31 (1), 1989; Davis, *Direct Methods for Sparse Linear Systems*, SIAM 2006,
//! chapter 7).

use std::borrow::Cow;
use std::cell::OnceCell;
use std::cmp::Reverse;
use std::collections::BinaryHeap;

use rayon::prelude::*;

use super::groups::{Pieces, Plan};
use super::kept::{self, Kept};
use super::lean::Lean;
use crate::dense::{DEPENDENT, SOFT_ROUNDING};

/// The rows from which a block is read and factorised by its entries. Below, the dense solve is as quick, and keeps the
/// rounding it always had.
pub(super) const LARGE: usize = 128;

/// One row's entries that are not zero: column and value.
pub(super) type Entries = Vec<(usize, f64)>;

/// A block's matrix `M`: dense where it is small; where it is large, its entries that are not zero, the dense matrix made only for who asks
/// for it. A sum over a row comes out the same bit for bit either way.
pub(super) struct Matrix<'a> {
    n: usize,
    dense: OnceCell<Cow<'a, [f64]>>,
    /// A large matrix's entries that are not zero; none for a small one.
    rows: Listed<'a>,
    /// The piece each of its rows belongs to, where they are known (`groups.rs`).
    pieces: &'a [usize],
    /// Set where it is a reduction's that leans ([`Matrix::leaning`]).
    lean: Option<Lean<'a>>,
}

/// Rows by their entries that are not zero, in the columns' order.
#[derive(Clone, Debug, Default, PartialEq)]
pub(super) struct Listed<'a> {
    rows: Cow<'a, [Entries]>,
    /// What stands on the diagonal in place of the rows' own entries there; none where theirs do. A block is solved with something
    /// added on its diagonal alone, and its entries are not written out again for that.
    diagonal: Vec<f64>,
}

impl<'a> Listed<'a> {
    /// The matrix whose rows are `rows`.
    pub(super) const fn new(rows: Cow<'a, [Entries]>) -> Self {
        Self { rows, diagonal: Vec::new() }
    }

    /// How many rows there are.
    pub(super) fn len(&self) -> usize {
        self.rows.len()
    }

    /// Row `i`'s entries, column and value.
    pub(super) fn row(&self, i: usize) -> impl Iterator<Item = (usize, f64)> + '_ {
        // No row is as long as the last number there is.
        let (at, own) = self.diagonal.get(i).map_or((usize::MAX, 0.0), |&own| (i, own));
        let row = self.rows.get(i).map_or(&[][..], Vec::as_slice);
        row.iter().map(move |&(k, v)| (k, if k == at { own } else { v }))
    }

    /// Its entry in row `i` and column `k`.
    fn at(&self, i: usize, k: usize) -> f64 {
        match self.diagonal.get(i) {
            Some(&own) if i == k => own,
            _ => entry_of(&self.rows, i, k),
        }
    }

    /// Adds `own` along the diagonal, and to each row what `others` gives for it off the diagonal, in the columns' order.
    fn add<I: Iterator<Item = (usize, f64)>>(&mut self, own: &[f64], others: Option<impl Fn(usize) -> I + Sync>) {
        self.diagonal = own.iter().enumerate().map(|(i, v)| self.at(i, i) + v).collect();
        // A diagonal's place that has no entry gets one, for its value to be read there.
        let has = |(i, row): (usize, &Entries)| row.binary_search_by_key(&i, |e| e.0).is_ok();
        if others.is_none() && self.rows.iter().enumerate().all(has) {
            return;
        }
        let whole = |(i, row): (usize, &Entries)| {
            let mut out = match &others {
                Some(others) => merged(row, others(i)),
                None => row.clone(),
            };
            if let Err(at) = out.binary_search_by_key(&i, |e| e.0) {
                out.insert(at, (i, 0.0));
            }
            out
        };
        self.rows = Cow::Owned(self.rows.par_iter().with_min_len(ROW_CHUNK).enumerate().map(whole).collect());
    }
}

/// A row's entries with `more`, in the columns' order, added.
fn merged(row: &[(usize, f64)], more: impl Iterator<Item = (usize, f64)>) -> Entries {
    let mut out = Vec::with_capacity(row.len());
    let mut left = row.iter().copied().peekable();
    for (k, v) in more {
        while let Some(e) = left.next_if(|e| e.0 <= k) {
            out.push(e);
        }
        match out.last_mut().filter(|e| e.0 == k) {
            Some((_, slot)) => *slot += v,
            None => out.push((k, v)),
        }
    }
    out.extend(left);
    out
}

/// Rows of a large matrix to a task as something is read off each.
pub(super) const ROW_CHUNK: usize = 128;

/// A matrix's rows, which several threads may read at once.
#[derive(Clone, Copy)]
pub(super) struct Rows<'m> {
    n: usize,
    dense: &'m [f64],
    listed: &'m Listed<'m>,
}

impl Rows<'_> {
    /// Row `i` times `x`, which is nothing but for `held`, by column.
    pub(super) fn times_held(&self, i: usize, x: &[f64], held: &[(usize, f64)]) -> f64 {
        match self.dense.get(i * self.n..(i + 1) * self.n) {
            // From −0, as an iterator's sum starts.
            Some(row) if self.listed.len() == 0 => {
                held.iter().fold(-0.0, |sum, &(k, v)| sum + row.get(k).copied().unwrap_or(0.0) * v)
            }
            _ => self.times(i, x),
        }
    }

    /// Calls `each` with row `i`'s entries, column and value.
    pub(super) fn each(&self, i: usize, mut each: impl FnMut(usize, f64)) {
        if self.listed.len() > 0 {
            for (k, v) in self.listed.row(i) {
                each(k, v);
            }
        } else if let Some(row) = self.dense.get(i * self.n..(i + 1) * self.n) {
            for (k, &v) in row.iter().enumerate() {
                each(k, v);
            }
        }
    }

    /// Row `i` times `x`.
    pub(super) fn times(&self, i: usize, x: &[f64]) -> f64 {
        // From −0, as an iterator's sum starts.
        let mut sum = -0.0;
        self.each(i, |k, v| sum += v * x.get(k).copied().unwrap_or(0.0));
        sum
    }
}

/// A large matrix's factors: tree by tree, or all its rows as one.
#[derive(Debug)]
pub(crate) enum Large {
    Pieces(Pieces),
    Whole(Factors),
}

impl Large {
    /// Solves for `rhs`, in place.
    pub(super) fn solve(&self, rhs: &mut [f64]) {
        match self {
            Self::Pieces(f) => f.solve(rhs),
            Self::Whole(f) => f.solve(rhs),
        }
    }
}

/// The entries of `row` that are not zero, looked for eight at a time: a large block's row is mostly noughts.
fn kept(row: &[f64]) -> Vec<(usize, f64)> {
    let mut out = Vec::new();
    for (at, eight) in row.chunks(8).enumerate() {
        if eight.iter().fold(0, |bits, v| bits | v.to_bits()) != 0 {
            out.extend(eight.iter().enumerate().filter(|(_, v)| **v != 0.0).map(|(k, &v)| (at * 8 + k, v)));
        }
    }
    out
}

/// The entry of `rows` in row `i` and column `k`.
pub(super) fn entry_of(rows: &[Entries], i: usize, k: usize) -> f64 {
    let Some(row) = rows.get(i) else { return 0.0 };
    let found = row.binary_search_by_key(&k, |&(c, _)| c).ok();
    found.and_then(|at| row.get(at)).map_or(0.0, |&(_, v)| v)
}

impl<'a> Matrix<'a> {
    /// Of the `n × n` matrix `m`, row-major.
    pub(super) fn of(m: &'a [f64], n: usize) -> Self {
        let rows = if n < LARGE { Vec::new() } else { m.chunks_exact(n).map(kept).collect() };
        Self {
            n,
            dense: OnceCell::from(Cow::Borrowed(m)),
            rows: Listed::new(Cow::Owned(rows)),
            pieces: &[],
            lean: None,
        }
    }

    /// Of `a`, whose entries that are not zero are `entries` if they are known (none given otherwise). With the entries `a` may be
    /// empty.
    pub(super) fn read(a: &'a [f64], entries: &'a [Entries], n: usize) -> Self {
        if entries.is_empty() {
            return Self::of(a, n);
        }
        let dense = if a.is_empty() { OnceCell::new() } else { OnceCell::from(Cow::Borrowed(a)) };
        Self { n, dense, rows: Listed::new(Cow::Borrowed(entries)), pieces: &[], lean: None }
    }

    /// Of `a`, read as [`Matrix::read`] does, with `own` added along its diagonal and to each row what `others` gives for it off the diagonal,
    /// in the columns' order.
    pub(super) fn with<I: Iterator<Item = (usize, f64)>>(
        (a, entries): (&'a [f64], &'a [Entries]),
        n: usize,
        (own, others): (&[f64], Option<impl Fn(usize) -> I + Sync>),
    ) -> Self {
        if n < LARGE {
            let mut m = a.to_vec();
            let mut add = |i: usize, k: usize, v: f64| {
                if let Some(slot) = m.get_mut(i * n + k) {
                    *slot += v;
                }
            };
            for (i, &v) in own.iter().enumerate() {
                for (k, v) in others.iter().flat_map(|others| others(i)) {
                    add(i, k, v);
                }
                add(i, i, v);
            }
            return Self { n, dense: OnceCell::from(Cow::Owned(m)), rows: Listed::default(), pieces: &[], lean: None };
        }
        let mut rows = Self::read(a, entries, n).rows;
        rows.add(own, others);
        Self { n, dense: OnceCell::new(), rows, pieces: &[], lean: None }
    }

    /// With the piece each of its rows belongs to (`groups.rs`).
    pub(super) fn in_pieces(self, pieces: &'a [usize]) -> Self {
        Self { pieces, ..self }
    }

    /// Whether it is large.
    pub(super) fn large(&self) -> bool {
        self.rows.len() > 0
    }

    /// The matrix, row-major.
    pub(super) fn dense(&self) -> &[f64] {
        self.dense.get_or_init(|| {
            let mut m = vec![0.0; self.n * self.n];
            for (i, out) in m.chunks_exact_mut(self.n.max(1)).enumerate() {
                for (k, v) in self.rows.row(i) {
                    if let Some(slot) = out.get_mut(k) {
                        *slot = v;
                    }
                }
            }
            Cow::Owned(m)
        })
    }

    /// Its entry in row `i` and column `k`.
    pub(super) fn at(&self, i: usize, k: usize) -> f64 {
        if self.large() {
            return self.rows.at(i, k);
        }
        self.dense.get().map_or(0.0, |m| crate::dense::at(m, self.n, i, k))
    }

    /// Its rows, to read.
    fn rows(&self) -> Rows<'_> {
        Rows { n: self.n, dense: self.dense.get().map_or(&[], |m| m), listed: &self.rows }
    }

    /// `of` its rows and each number under `count`, in their order: a large matrix's side by side.
    pub(super) fn map<T: Send>(&self, count: usize, of: impl Fn(Rows<'_>, usize) -> T + Sync + Send) -> Vec<T> {
        let rows = self.rows();
        if self.large() {
            return (0..count).into_par_iter().with_min_len(ROW_CHUNK).map(|k| of(rows, k)).collect();
        }
        (0..count).map(|k| of(rows, k)).collect()
    }

    /// Every row times `x`, and the sum of its terms' sizes.
    pub(super) fn products(&self, x: &[f64]) -> Vec<(f64, f64)> {
        if !self.large() {
            return crate::dense::products(self.dense(), x);
        }
        self.map(self.n, |rows, i| {
            let (mut sum, mut size) = (0.0, 0.0);
            rows.each(i, |k, v| {
                let push = v * x.get(k).copied().unwrap_or(0.0);
                sum += push;
                size += push.abs();
            });
            (sum, size)
        })
    }

    /// The rows and columns `free` of a large matrix, numbered by their places in `free`.
    fn among(&self, free: &[usize]) -> Vec<Entries> {
        let mut place = vec![None; self.n];
        for (r, &i) in free.iter().enumerate() {
            if let Some(slot) = place.get_mut(i) {
                *slot = Some(r);
            }
        }
        let of = |k: usize| place.get(k).copied().flatten();
        free.iter().map(|&i| self.rows.row(i).filter_map(|(k, v)| of(k).map(|c| (c, v))).collect()).collect()
    }

    /// A large matrix's rows `free` factorised, each measured against `reference`; `None` where one depends on the others.
    fn factors(&self, free: &[usize], reference: &[f64]) -> Option<Large> {
        if let Some(plan) = Plan::new(&self.rows, self.pieces, free, reference) {
            let own: Vec<f64> = free.iter().map(|&i| self.at(i, i)).collect();
            return plan.factorise(&self.rows, free, reference, tiny(&own, reference)).map(Large::Pieces);
        }
        Factors::of(self.among(free), reference).map(Large::Whole)
    }

    /// The matrix, a reduction's.
    pub(super) fn leaning(self, lean: Lean<'a>) -> Self {
        Self { lean: Some(lean), ..self }
    }

    /// Leans `x`, its rows `free` just solved for by [`Matrix::solve_among`], to its block's least answer where it is such
    /// a reduction's.
    pub(super) fn lean(&self, free: &[usize], x: &mut [f64], kept: &Kept) {
        if let Some(lean) = &self.lean {
            kept.lean(free, lean, x);
        }
    }

    /// Solves the rows `free` among themselves for `rhs`, in place, each measured against `reference`: a large matrix by
    /// its entries, any other, and one whose rows depend on one another, dense, by what is `kept` of it ([`Kept::solve`]). `false` only if an
    /// entry is not finite.
    pub(super) fn solve_among(&self, free: &[usize], rhs: &mut [f64], (reference, kept): (&[f64], &mut Kept)) -> bool {
        if self.large() {
            // The same rows are solved again for other bounds, round after round (`series.rs`, `coulomb.rs`), and turn after turn.
            if kept.again(free, rhs) {
                return true;
            }
            if let Some(factors) = self.factors(free, reference) {
                factors.solve(rhs);
                kept.keep(free, kept::Factors::Large(factors));
                return true;
            }
        }
        kept.solve((self.dense(), self.n), (free, reference), rhs)
    }
}

/// A row's entry in column `k`, 0 where it has none.
fn entry(row: &[(usize, f64)], k: usize) -> f64 {
    row.iter().find(|(c, _)| *c == k).map_or(0.0, |(_, v)| *v)
}

/// The order the rows are eliminated in: the rigid row whose pivot is the largest share of its `reference` as long as it is
/// not dependent, then the soft row that meets the fewest others.
///
/// A soft row needs no order for its accuracy: what stands on its diagonal makes what is left definite, and a definite
/// matrix is factorised as well in any (Higham, *Accuracy and Stability of Numerical Algorithms*, 2nd ed., section
/// 10.1). Their order is what the work hangs on: a pump's row taken first joins every group on its shaft to every other.
struct Order<'a> {
    /// The rigid rows left by the share they had each time it changed, the largest first and the first row of two alike. Only
    /// the last share of a row counts: the others are passed over.
    rigid: BinaryHeap<(Share, Reverse<usize>)>,
    /// Each rigid row's share now; none for one that is done.
    shares: Vec<Option<Share>>,
    /// The soft rows left, in their order.
    soft: Vec<usize>,
    /// What the last soft row met: a row that meets fewer is taken as soon as it is found.
    least: usize,
    reference: &'a [f64],
    tiny: f64,
}

/// A pivot as a share of its reference, ordered as its bits: every one is finite and none is less than nothing.
#[derive(Clone, Copy, PartialEq)]
struct Share(f64);

impl Eq for Share {}

impl PartialOrd for Share {
    fn partial_cmp(&self, other: &Self) -> Option<core::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Share {
    fn cmp(&self, other: &Self) -> core::cmp::Ordering {
        self.0.total_cmp(&other.0)
    }
}

impl<'a> Order<'a> {
    fn new(pivots: &[f64], reference: &'a [f64], tiny: f64) -> Self {
        let soft = (0..pivots.len()).filter(|&i| reference.get(i).is_some_and(|r| *r < 0.0)).collect();
        let (rigid, shares) = (BinaryHeap::with_capacity(pivots.len()), vec![None; pivots.len()]);
        let mut order = Self { rigid, shares, soft, least: 0, reference, tiny };
        for (i, &p) in pivots.iter().enumerate() {
            if !reference.get(i).is_some_and(|r| *r < 0.0) {
                order.stands(i, p);
            }
        }
        order
    }

    /// Row `i`'s pivot is `p` now.
    fn changed(&mut self, i: usize, p: f64) {
        if self.shares.get(i).is_some_and(Option::is_some) {
            self.stands(i, p);
        }
    }

    fn stands(&mut self, i: usize, p: f64) {
        let r = self.reference.get(i).copied().unwrap_or(0.0);
        let share = Share(if p < self.tiny { 0.0 } else { p / kn_math::det::max(r, p) });
        if let Some(slot) = self.shares.get_mut(i).filter(|slot| **slot != Some(share)) {
            *slot = Some(share);
            self.rigid.push((share, Reverse(i)));
        }
    }

    /// The next row. `None` where one is dependent on those before it, or lost in rounding.
    fn next(&mut self, rows: &[Entries], (pivots, own): (&[f64], &[f64])) -> Option<usize> {
        let of = |v: &[f64], i: usize| v.get(i).copied().unwrap_or(0.0);
        while let Some((share, Reverse(i))) = self.rigid.pop() {
            let Some(slot) = self.shares.get_mut(i).filter(|slot| **slot == Some(share)) else { continue };
            *slot = None;
            let p = of(pivots, i);
            return (p >= self.tiny && p >= DEPENDENT * of(self.reference, i)).then_some(i);
        }
        let mut fewest: Option<(usize, usize)> = None;
        for (at, &i) in self.soft.iter().enumerate() {
            let meets = rows.get(i).map_or(0, Vec::len);
            if fewest.is_none_or(|(_, least)| meets < least) {
                fewest = Some((at, meets));
                if meets < self.least {
                    break;
                }
            }
        }
        let (at, meets) = fewest?;
        let i = self.soft.remove(at);
        self.least = meets;
        let p = of(pivots, i);
        (p > f64::MIN_POSITIVE * 1e10 && p >= SOFT_ROUNDING * of(own, i)).then_some(i)
    }
}

/// Under this a pivot of a matrix with the diagonal `own` is nought, its rows measured against `reference`.
fn tiny(own: &[f64], reference: &[f64]) -> f64 {
    let scale = own
        .iter()
        .zip(reference)
        .map(|(d, &r)| if r > 0.0 { kn_math::det::min(d.abs(), r) } else { d.abs() })
        .fold(0.0, kn_math::det::max);
    kn_math::det::max(scale * 1e-12, f64::MIN_POSITIVE * 1e10)
}

/// An eliminated row: its place, its pivot and its column of `L`.
type Eliminated = (usize, f64, Entries);

/// A large matrix's `L D Lᵀ`: the rows in the order they were eliminated, each with its pivot and its column of `L`.
#[derive(Debug)]
pub(super) struct Factors {
    done: Vec<Eliminated>,
}

impl Factors {
    /// Of the symmetric matrix whose entries `rows` holds, each row measured against `reference` as
    /// `solve_symmetric` measures it. `None` where a row depends on the others or an entry is not finite: that solve
    /// then finds the least answer.
    fn of(rows: Vec<Entries>, reference: &[f64]) -> Option<Self> {
        let own: Vec<f64> = rows.iter().enumerate().map(|(i, row)| entry(row, i)).collect();
        Self::within(rows, reference, tiny(&own, reference))
    }

    /// [`Factors::of`] a matrix that is part of a larger one, in which a pivot under `tiny` is nought.
    pub(super) fn within(mut rows: Vec<Entries>, reference: &[f64], tiny: f64) -> Option<Self> {
        let n = rows.len();
        if rows.iter().flatten().any(|(_, v)| !v.is_finite()) {
            return None;
        }
        let mut pivots: Vec<f64> = rows.iter().enumerate().map(|(i, row)| entry(row, i)).collect();
        let own = pivots.clone();
        let mut order = Order::new(&pivots, reference, tiny);
        let mut done: Vec<Eliminated> = Vec::with_capacity(n);
        // The row being changed, its entries by column, and which columns it has.
        let (mut full, mut has) = (vec![0.0; n], vec![false; n]);
        while done.len() < n {
            let p = order.next(&rows, (&pivots, &own))?;
            let d = pivots.get(p).copied().unwrap_or(0.0);
            let column: Vec<(usize, f64)> =
                core::mem::take(rows.get_mut(p)?).into_iter().filter(|(k, _)| *k != p).collect();
            for &(i, v) in &column {
                subtract(rows.get_mut(i)?, (p, v / d, &column), (&mut full, &mut has));
                if let (Some(slot), Some(row)) = (pivots.get_mut(i), rows.get(i)) {
                    *slot = entry(row, i);
                    order.changed(i, *slot);
                }
            }
            done.push((p, d, column.into_iter().map(|(k, v)| (k, v / d)).collect()));
        }
        Some(Self { done })
    }

    /// Solves for `rhs` in place.
    pub(super) fn solve(&self, rhs: &mut [f64]) {
        for (p, _, column) in &self.done {
            let z = rhs.get(*p).copied().unwrap_or(0.0);
            for &(k, l) in column {
                if let Some(slot) = rhs.get_mut(k) {
                    *slot -= l * z;
                }
            }
        }
        for (p, d, column) in self.done.iter().rev() {
            let known: f64 = column.iter().map(|&(k, l)| l * rhs.get(k).copied().unwrap_or(0.0)).sum();
            if let Some(slot) = rhs.get_mut(*p) {
                *slot = *slot / d - known;
            }
        }
    }
}

/// Takes `l` times the pivot's row `column` off `row`, and the pivot's own column `p` out of it. `full` and `has` are
/// room for one row, all nought before and after.
fn subtract(
    row: &mut Vec<(usize, f64)>,
    (p, l, column): (usize, f64, &[(usize, f64)]),
    (full, has): (&mut [f64], &mut [bool]),
) {
    row.retain(|(k, _)| *k != p);
    for &(k, v) in &*row {
        if let (Some(slot), Some(there)) = (full.get_mut(k), has.get_mut(k)) {
            (*slot, *there) = (v, true);
        }
    }
    for &(k, v) in column {
        if let (Some(slot), Some(there)) = (full.get_mut(k), has.get_mut(k)) {
            *slot -= l * v;
            if !*there {
                *there = true;
                row.push((k, 0.0));
            }
        }
    }
    for (k, v) in row {
        if let (Some(slot), Some(there)) = (full.get_mut(*k), has.get_mut(*k)) {
            *v = *slot;
            (*slot, *there) = (0.0, false);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Factors, Kept, LARGE, Matrix, kept};
    use crate::dense::{SOFT, at, solve_symmetric};

    fn count(n: usize) -> f64 {
        f64::from(u32::try_from(n).unwrap())
    }

    /// `groups` of `each` rows, every row meeting its group's, and each group's first row meeting every other's.
    fn block(groups: usize, each: usize, soft: f64) -> (Vec<f64>, usize) {
        let n = groups * each;
        let mut m = vec![0.0; n * n];
        for i in 0..n {
            for k in 0..n {
                let (gi, gk) = (i / each, k / each);
                let first = i % each == 0 && k % each == 0;
                let shared = if gi == gk { 1.0 / (1.0 + count(i.abs_diff(k))) } else { 0.0 };
                let shaft = if first { 0.3 } else { 0.0 };
                m[i * n + k] = shared + shaft + if i == k { soft } else { 0.0 };
            }
        }
        (m, n)
    }

    #[test]
    fn a_large_block_is_solved_as_the_dense_solve_does() {
        for (reference, soft) in [(SOFT, 0.2), (1.5, 0.2)] {
            let (m, n) = block(20, 8, soft);
            assert!(n >= LARGE);
            let rhs: Vec<f64> = (0..n).map(|i| count(i * 37 % 11) - 5.0).collect();
            let free: Vec<usize> = (0..n).filter(|i| i % 9 != 4).collect();
            let f = free.len();
            let mut ours: Vec<f64> = free.iter().map(|&i| rhs[i]).collect();
            let mut dense = ours.clone();
            let matrix = Matrix::of(&m, n);
            assert!(Factors::of(matrix.among(&free), &vec![reference; f]).is_some());
            assert!(matrix.solve_among(&free, &mut ours, (&vec![reference; f], &mut Kept::default())));
            let mut sub: Vec<f64> =
                free.iter().flat_map(|&i| free.iter().map(move |&k| (i, k))).map(|(i, k)| at(&m, n, i, k)).collect();
            assert!(solve_symmetric(&mut sub, &mut dense, &vec![reference; f], f));
            for (a, b) in ours.iter().zip(&dense) {
                assert!((a - b).abs() < 1e-10, "{a} against {b}");
            }
        }
    }

    #[test]
    fn a_row_that_repeats_another_goes_to_the_dense_solve() {
        let (mut m, n) = block(20, 8, 0.0);
        for k in 0..n {
            m[n + k] = m[k];
        }
        for i in 0..n {
            m[i * n + 1] = m[i * n];
        }
        let free: Vec<usize> = (0..n).collect();
        assert!(Factors::of(Matrix::of(&m, n).among(&free), &vec![1.5; n]).is_none());
        let mut x = vec![1.0; n];
        assert!(Matrix::of(&m, n).solve_among(&free, &mut x, (&vec![1.5; n], &mut Kept::default())));
        // The two share the push evenly, as the least answer does.
        assert!((x[0] - x[1]).abs() < 1e-9 * x[0].abs(), "{} and {}", x[0], x[1]);
    }

    #[test]
    fn a_matrix_with_more_added_reads_the_same_large_or_dense() {
        let (a, n) = block(20, 8, 0.0);
        let more = [(3, 3, 0.5), (3, 157, -0.25), (157, 3, -0.25), (0, 1, 2.0)];
        let entries: Vec<_> = a.chunks_exact(n).map(kept).collect();
        let own: Vec<f64> = (0..n).map(|i| if i == 3 { 0.5 } else { 0.0 }).collect();
        let others = |i: usize| more.iter().filter(move |m| m.0 == i && m.1 != i).map(|m| (m.1, m.2));
        let large = Matrix::with((&a, &entries), n, (&own, Some(others)));
        assert_eq!(large.rows, Matrix::with((&a, &[]), n, (&own, Some(others))).rows);
        let mut dense = a.clone();
        for (i, k, v) in more {
            dense[i * n + k] += v;
        }
        assert_eq!(large.dense(), &dense[..]);
        let x: Vec<f64> = (0..n).map(|i| count(i % 7) - 3.0).collect();
        for i in 0..n {
            let sum: f64 = (0..n).map(|k| at(&dense, n, i, k) * x[k]).sum();
            assert_eq!(large.rows().times(i, &x).to_bits(), sum.to_bits());
            assert_eq!(large.at(i, 3), at(&dense, n, i, 3));
        }
    }
}
