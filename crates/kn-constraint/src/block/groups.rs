//! A large block factorised tree by tree.
//!
//! Most of a large block's rows act on one tree each, and meet only the rows of that tree: a wagon's wheels on its rails, its
//! suspension's stops. The few that act on two, its couplers, are all that joins it to the next. So each tree's own free rows
//! are eliminated first, as one small dense matrix, which leaves a matrix over the rows they share, and that one is factorised
//! by its entries (`sparse.rs`). It is the same `L D Lᵀ` in another order of the rows: George's nested dissection with the
//! trees for its pieces and their couplings for its separators ("Nested dissection of a regular finite element mesh", *SIAM J.
//! Numer. Anal.* 10 (2), 1973; Davis, *Direct Methods for Sparse Linear Systems*, SIAM 2006, section 7.6). A dense piece is worked
//! through in whole rows, where a row of entries is looked through for each place.
//!
//! **The order within.** As in the whole matrix, the rigid rows go first, by the largest share of what they are measured against, so
//! that a row that repeats others shows as a pivot too small. A piece's soft rows go before the rows it shares only where those
//! are all soft too: a rigid row is told from its likes before any soft one is taken.

use std::borrow::Cow;
use std::collections::BTreeMap;

use rayon::prelude::*;

use super::sparse::{Entries, Factors, Listed, ROW_CHUNK};
use crate::dense::{DEPENDENT, SOFT_ROUNDING};
use crate::rows::{Kind, Owner, Row, row_trees};

/// Pieces to a task, at least.
const PIECES: usize = 4;

/// A row that belongs to no piece.
pub(super) const SHARED: usize = usize::MAX;

/// One piece's rows, eliminated.
#[derive(Debug)]
struct Piece {
    /// Its own rows by their places among the free ones, then the shared rows they meet by theirs among the shared.
    own: Vec<usize>,
    across: Vec<usize>,
    /// Its rows in the order they were eliminated.
    order: Vec<Pivot>,
    /// What stood in each of those rows as it was eliminated, over the rows in that order and then `across`, from its diagonal on.
    upper: Vec<f64>,
}

/// A row of a piece: its place in `Piece::own`, its diagonal, what it is measured against, and its pivot.
#[derive(Debug)]
struct Pivot {
    row: usize,
    own: f64,
    against: f64,
    d: f64,
}

/// A large matrix's `L D Lᵀ`, piece by piece, and that of what is left over the shared rows.
#[derive(Debug)]
pub(super) struct Pieces {
    pieces: Vec<Piece>,
    shared: Vec<usize>,
    rest: Rest,
}

/// What is left over the shared rows, factorised.
#[derive(Debug)]
enum Rest {
    /// By its entries, where most are nought.
    Listed(Factors),
    /// As one more piece, where most are not.
    Full(Piece),
}

impl Rest {
    /// Of the matrix whose entries are `rows`: `None` where a row depends on the others or an entry is not finite.
    fn of(rows: Vec<Entries>, reference: &[f64], tiny: f64) -> Option<Self> {
        let n = rows.len();
        if 2 * rows.iter().map(Vec::len).sum::<usize>() < n * n {
            return Factors::within(rows, reference, tiny).map(Self::Listed);
        }
        let all: Vec<usize> = (0..n).collect();
        let rows = Listed::new(Cow::Owned(rows));
        let made = Piece::new(all.clone(), &rows, &all, (&all, &mut vec![SHARED; n]), (reference, tiny));
        made.map(|(piece, _)| Self::Full(piece))
    }

    /// Solves for `rhs` in place.
    fn solve(&self, rhs: &mut [f64]) {
        match self {
            Self::Listed(f) => f.solve(rhs),
            Self::Full(piece) => {
                let mut x: Vec<f64> = piece.own().map(|r| get(rhs, r)).collect();
                piece.down(&mut x);
                piece.up(&mut x);
                for (r, &v) in piece.own().zip(&x) {
                    set(rhs, r, v);
                }
            }
        }
    }
}

/// Which of the rows `free` go to which piece.
pub(super) struct Plan {
    /// Each free row's piece, or [`SHARED`].
    piece: Vec<usize>,
    shared: Vec<usize>,
    /// Each row of the whole matrix by its place in `free`.
    place: Vec<usize>,
}

/// The piece each of a large block's rows `members` belongs to: its tree's, or none where it acts on two. A compliant coupling joins the trees
/// its rows act on into one piece, but for a tree that several couplings act on, whose rows none of them has: of pumps on one shaft, each with ten
/// cylinders on its manifold, only the pumps' rows meet another manifold's.
pub(super) fn pieces(rows: &[Row], members: &[usize]) -> Vec<usize> {
    let row = |r: &usize| rows.get(*r);
    let coupling = |row: &Row| match (row.kind, row.owner) {
        (Kind::Compliant { .. }, Owner::Coupling(ci)) => Some(ci),
        _ => None,
    };
    // Each tree that a coupling acts on: which, and none where several do.
    let mut joined: BTreeMap<usize, Option<usize>> = BTreeMap::new();
    for (row, ci) in members.iter().filter_map(row).filter_map(|row| Some((row, coupling(row)?))) {
        for tree in row_trees(row).into_iter().flatten() {
            let of = joined.entry(tree).or_insert(Some(ci));
            if *of != Some(ci) {
                *of = None;
            }
        }
    }
    // A coupling's piece is numbered from the top, under the one that says none: no block has as many trees.
    let piece = |tree: usize| match joined.get(&tree) {
        None => tree,
        Some(None) => SHARED,
        Some(Some(ci)) => SHARED - 1 - ci,
    };
    let of = |row: &Row| {
        let mut on = row_trees(row).into_iter().flatten().map(piece);
        on.next().filter(|first| on.all(|p| p == *first)).unwrap_or(SHARED)
    };
    members.iter().map(|r| row(r).map_or(SHARED, of)).collect()
}

fn get(v: &[f64], i: usize) -> f64 {
    v.get(i).copied().unwrap_or(0.0)
}

fn set<T>(v: &mut [T], i: usize, to: T) {
    if let Some(slot) = v.get_mut(i) {
        *slot = to;
    }
}

impl Plan {
    /// Of the rows `free` of the matrix whose entries are `rows`, each row's piece in `pieces`: a row that meets one of another piece
    /// is shared. `None` where there is nothing to gain or a rigid shared row would come after a soft row.
    pub(super) fn new(rows: &Listed<'_>, pieces: &[usize], free: &[usize], reference: &[f64]) -> Option<Self> {
        if pieces.is_empty() {
            return None;
        }
        let mut place = vec![SHARED; rows.len()];
        for (r, &i) in free.iter().enumerate() {
            set(&mut place, i, r);
        }
        let of = |i: usize| pieces.get(i).copied().unwrap_or(SHARED);
        let is_free = |k: usize| place.get(k).is_some_and(|&p| p != SHARED);
        let piece: Vec<usize> = free
            .par_iter()
            .with_min_len(ROW_CHUNK)
            .map(|&i| {
                let own = of(i);
                let mut near = rows.row(i).map(|(k, _)| k);
                if near.any(|k| of(k) != own && of(k) != SHARED && is_free(k)) { SHARED } else { own }
            })
            .collect();
        let shared: Vec<usize> = (0..free.len()).filter(|&r| piece.get(r) == Some(&SHARED)).collect();
        let soft = |r: usize| get(reference, r) < 0.0;
        if 2 * shared.len() > free.len()
            || shared.iter().any(|&r| !soft(r)) && (0..free.len()).any(|r| soft(r) && piece.get(r) != Some(&SHARED))
        {
            return None;
        }
        Some(Self { piece, shared, place })
    }

    /// Factorises it: `None` where a row depends on the others or an entry is not finite. A pivot under `tiny` is nought.
    pub(super) fn factorise(self, rows: &Listed<'_>, free: &[usize], reference: &[f64], tiny: f64) -> Option<Pieces> {
        let Self { piece, shared, place } = self;
        let mut by_piece: Vec<(usize, usize)> =
            piece.iter().enumerate().filter(|(_, p)| **p != SHARED).map(|(r, &p)| (p, r)).collect();
        by_piece.sort_unstable();
        // Each shared row's place among the shared, and the matrix over them, an entry added to as the pieces go.
        let mut among = vec![SHARED; free.len()];
        for (s, &r) in shared.iter().enumerate() {
            set(&mut among, r, s);
        }
        let shared_at = |k: usize| place.get(k).and_then(|&r| among.get(r)).copied().unwrap_or(SHARED);
        let mut rest: Vec<Entries> = shared
            .iter()
            .filter_map(|&r| free.get(r))
            .map(|&i| rows.row(i).map(|(k, v)| (shared_at(k), v)).filter(|e| e.0 != SHARED).collect())
            .collect();
        let chunks: Vec<&[(usize, usize)]> = by_piece.chunk_by(|a, b| a.0 == b.0).collect();
        // Each piece on its own, with where a free row stands in it; then what they leave, in their order.
        let made: Vec<Option<(Piece, Vec<f64>)>> = chunks
            .into_par_iter()
            .with_min_len(PIECES)
            .map_init(
                || vec![SHARED; free.len()],
                |spot, chunk| {
                    let own: Vec<usize> = chunk.iter().map(|c| c.1).collect();
                    let made = Piece::new(own, rows, free, (&place, spot), (reference, tiny));
                    if let Some((piece, _)) = &made {
                        for &r in piece.own.iter().chain(&piece.across) {
                            set(spot, r, SHARED);
                        }
                    }
                    made
                },
            )
            .collect();
        let mut pieces = Vec::with_capacity(made.len());
        for made in made {
            let (mut piece, left) = made?;
            for r in &mut piece.across {
                *r = among.get(*r).copied().unwrap_or(SHARED);
            }
            for (row, &s) in left.chunks_exact(piece.across.len().max(1)).zip(&piece.across) {
                let Some(to) = rest.get_mut(s) else { continue };
                for (&v, &k) in row.iter().zip(&piece.across) {
                    match to.binary_search_by_key(&k, |e| e.0) {
                        Ok(at) => to.get_mut(at)?.1 += v,
                        Err(at) => to.insert(at, (k, v)),
                    }
                }
            }
            pieces.push(piece);
        }
        let reference: Vec<f64> = shared.iter().map(|&r| get(reference, r)).collect();
        Some(Pieces { pieces, shared, rest: Rest::of(rest, &reference, tiny)? })
    }
}

impl Piece {
    /// The rows `own` eliminated, and what that adds to the matrix over the shared rows they meet (given by their places among the
    /// free rows for now).
    fn new(
        own: Vec<usize>,
        rows: &Listed<'_>,
        free: &[usize],
        (place, spot): (&[usize], &mut [usize]),
        (reference, tiny): (&[f64], f64),
    ) -> Option<(Self, Vec<f64>)> {
        let p = own.len();
        let row_of = |r: usize| free.get(r).into_iter().flat_map(|&i| rows.row(i));
        let place = |k: usize| place.get(k).copied().filter(|&r| r != SHARED);
        for (k, &r) in own.iter().enumerate() {
            set(spot, r, k);
        }
        let mut across = Vec::new();
        for r in own.iter().flat_map(|&r| row_of(r)).filter_map(|(k, _)| place(k)) {
            if spot.get(r) == Some(&SHARED) {
                set(spot, r, p + across.len());
                across.push(r);
            }
        }
        let q = p + across.len();
        let mut m = vec![0.0; q * q];
        for (at, &r) in own.iter().enumerate() {
            for (k, v) in row_of(r).filter_map(|(k, v)| place(k).and_then(|k| spot.get(k)).map(|&k| (k, v))) {
                if !v.is_finite() {
                    return None;
                }
                set(&mut m, at * q + k, v);
                set(&mut m, k * q + at, v);
            }
        }
        let against = |k: usize| own.get(k).map_or(0.0, |&r| get(reference, r));
        let mut order: Vec<Pivot> =
            (0..p).map(|k| Pivot { row: k, own: get(&m, k * q + k), against: against(k), d: 0.0 }).collect();
        for i in 0..p {
            let k = next((&m, q), (order.get(i..)?, i), tiny)? + i;
            order.swap(i, k);
            swap(&mut m, q, (i, k));
            let d = get(&m, i * q + i);
            let pivot = order.get_mut(i)?;
            let stands = if pivot.against < 0.0 {
                d > f64::MIN_POSITIVE * 1e10 && d >= SOFT_ROUNDING * pivot.own
            } else {
                d >= tiny && d >= DEPENDENT * pivot.against
            };
            if !stands {
                return None;
            }
            pivot.d = d;
            let (done, left) = m.split_at_mut((i + 1) * q);
            let row = done.get(i * q..)?;
            for (r, to) in left.chunks_exact_mut(q).enumerate() {
                let (Some(from), Some(to)) = (row.get(i + 1 + r..), to.get_mut(i + 1 + r..)) else { continue };
                let v = from.first().copied().unwrap_or(0.0);
                if v == 0.0 {
                    continue;
                }
                let l = v / d;
                for (slot, u) in to.iter_mut().zip(from) {
                    *slot -= l * u;
                }
            }
        }
        // Only a row's end from its diagonal on was carried: the rest of what is left mirrors it.
        let left =
            (p..q).flat_map(|r| (p..q).map(move |k| (r.min(k), r.max(k)))).map(|(r, k)| get(&m, r * q + k)).collect();
        m.truncate(p * q);
        Some((Self { own, across, order, upper: m }, left))
    }

    /// Takes what its rows ask for off the others' in `x` (its own rows in the order they were eliminated, then those it shares).
    fn down(&self, x: &mut [f64]) {
        for (i, (pivot, row)) in self.order.iter().zip(self.rows()).enumerate() {
            let z = get(x, i) / pivot.d;
            for (slot, u) in x.iter_mut().zip(row).skip(i + 1) {
                *slot -= u * z;
            }
        }
    }

    /// Its own rows' answers, those of the rows it shares known in `x`.
    fn up(&self, x: &mut [f64]) {
        for (i, (pivot, row)) in self.order.iter().zip(self.rows()).enumerate().rev() {
            let known: f64 = row.iter().zip(&*x).skip(i + 1).map(|(u, x)| u * x).sum();
            let to = (get(x, i) - known) / pivot.d;
            set(x, i, to);
        }
    }

    fn rows(&self) -> core::slice::ChunksExact<'_, f64> {
        self.upper.chunks_exact((self.own.len() + self.across.len()).max(1))
    }

    /// Its own rows by their places among the free ones, in the order they were eliminated.
    fn own(&self) -> impl Iterator<Item = usize> + '_ {
        self.order.iter().map(|pivot| self.own.get(pivot.row).copied().unwrap_or(SHARED))
    }
}

/// Puts row and column `k` of the symmetric `q × q` matrix `m`, known from its diagonal on, in the place of `i ≤ k`, and `i`'s in `k`'s.
fn swap(m: &mut [f64], q: usize, (i, k): (usize, usize)) {
    if i == k {
        return;
    }
    m.swap(i * q + i, k * q + k);
    for a in 0..i {
        m.swap(a * q + i, a * q + k);
    }
    for a in i + 1..k {
        m.swap(i * q + a, a * q + k);
    }
    for a in k + 1..q {
        m.swap(i * q + a, k * q + a);
    }
}

/// Which of the rows `left`, a piece's own from place `from` on, is next: the rigid row whose pivot is the largest share of what it is
/// measured against, the first of two alike; with none left, the first soft one.
fn next((m, q): (&[f64], usize), (left, from): (&[Pivot], usize), tiny: f64) -> Option<usize> {
    let mut best: Option<(usize, f64, usize)> = None;
    let mut soft: Option<(usize, usize)> = None;
    for (at, pivot) in left.iter().enumerate() {
        if pivot.against < 0.0 {
            if soft.is_none_or(|(_, row)| pivot.row < row) {
                soft = Some((at, pivot.row));
            }
            continue;
        }
        let k = from + at;
        let p = get(m, k * q + k);
        let share = if p < tiny { 0.0 } else { p / kn_math::det::max(pivot.against, p) };
        if best.is_none_or(|(_, most, row)| share > most || share == most && pivot.row < row) {
            best = Some((at, share, pivot.row));
        }
    }
    best.map(|b| b.0).or(soft.map(|s| s.0))
}

impl Pieces {
    /// Solves for `rhs` in place.
    pub(super) fn solve(&self, rhs: &mut [f64]) {
        let mut rest: Vec<f64> = self.shared.iter().map(|&r| get(rhs, r)).collect();
        let mut x: Vec<f64> = Vec::new();
        for piece in &self.pieces {
            x.clear();
            x.extend(piece.own().map(|r| get(rhs, r)));
            x.resize(piece.own.len() + piece.across.len(), 0.0);
            piece.down(&mut x);
            for (r, &v) in piece.own().zip(&x) {
                set(rhs, r, v);
            }
            for (&s, &v) in piece.across.iter().zip(x.iter().skip(piece.own.len())) {
                if let Some(slot) = rest.get_mut(s) {
                    *slot += v;
                }
            }
        }
        self.rest.solve(&mut rest);
        for piece in &self.pieces {
            x.clear();
            x.extend(piece.own().map(|r| get(rhs, r)));
            x.extend(piece.across.iter().map(|&s| get(&rest, s)));
            piece.up(&mut x);
            for (r, &v) in piece.own().zip(&x) {
                set(rhs, r, v);
            }
        }
        for (&r, &v) in self.shared.iter().zip(&rest) {
            set(rhs, r, v);
        }
    }
}

#[cfg(test)]
mod tests {
    use std::borrow::Cow;

    use super::super::kept::Kept;
    use super::super::sparse::{Entries, Listed, Matrix};
    use super::{Plan, Rest, SHARED};
    use crate::dense::{SOFT, at, solve_symmetric};

    /// `bodies` in a row of six freedoms each, `each` rows on every one alone and one on each two neighbours: the rows' matrix by
    /// their entries and whole, `soft` on its diagonal, and each row's piece.
    fn train(bodies: usize, each: usize, soft: f64) -> (Vec<Entries>, Vec<f64>, Vec<usize>) {
        let mut seed = 7_u64;
        let mut draw = || {
            seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
            f64::from(u32::try_from(seed >> 40).unwrap()) / f64::from(1 << 23) - 1.0
        };
        let (mut rows, mut pieces) = (Vec::new(), Vec::new());
        for b in 0..bodies {
            for k in 0..=each {
                let couples = k == each;
                if couples && b + 1 == bodies {
                    continue;
                }
                let mut j = vec![0.0; 6 * bodies];
                for slot in j.iter_mut().skip(6 * b).take(if couples { 12 } else { 6 }) {
                    *slot = draw();
                }
                rows.push(j);
                pieces.push(if couples { SHARED } else { b });
            }
        }
        let n = rows.len();
        let mut m = Vec::with_capacity(n * n);
        for (i, a) in rows.iter().enumerate() {
            for (k, b) in rows.iter().enumerate() {
                let meet: f64 = a.iter().zip(b).map(|(x, y)| x * y).sum();
                m.push(meet + if i == k { soft } else { 0.0 });
            }
        }
        let entries =
            m.chunks_exact(n).map(|r| r.iter().copied().enumerate().filter(|e| e.1 != 0.0).collect()).collect();
        (entries, m, pieces)
    }

    /// Twenty groups of seven rows and a pump's each, the pumps on one shaft: the groups are its pieces, and what they leave over the pumps' rows, full,
    /// one more. Its answer is the dense solve's.
    #[test]
    fn groups_on_one_shaft_are_solved_group_by_group_as_whole() {
        let (groups, each) = (20_usize, 8_usize);
        let n = groups * each;
        let near = |i: usize, k: usize| 1.0 / f64::from(1 + u32::try_from(i.abs_diff(k)).unwrap());
        let value = |i: usize, k: usize| {
            let own = if i / each == k / each { near(i, k) } else { 0.0 };
            own + if i.is_multiple_of(each) && k.is_multiple_of(each) { 0.3 } else { 0.0 }
                + if i == k { 0.2 } else { 0.0 }
        };
        let m: Vec<f64> = (0..n * n).map(|at| value(at / n, at % n)).collect();
        let entries: Vec<Entries> =
            m.chunks_exact(n).map(|r| r.iter().copied().enumerate().filter(|e| e.1 != 0.0).collect()).collect();
        let pieces: Vec<usize> = (0..n).map(|i| if i % each == 0 { SHARED } else { i / each }).collect();
        let (free, against): (Vec<usize>, Vec<f64>) = ((0..n).collect(), vec![SOFT; n]);
        let listed = Listed::new(Cow::Borrowed(&entries));
        let made = Plan::new(&listed, &pieces, &free, &against).unwrap().factorise(&listed, &free, &against, 1e-12);
        let made = made.unwrap();
        assert!(matches!(made.rest, Rest::Full(_)) && made.shared.len() == groups);
        let mut ours: Vec<f64> = (0..n).map(|i| f64::from(u32::try_from(i * 37 % 11).unwrap()) - 5.0).collect();
        let mut whole = ours.clone();
        made.solve(&mut ours);
        assert!(solve_symmetric(&mut m.clone(), &mut whole, &against, n));
        for (a, b) in ours.iter().zip(&whole) {
            assert!((a - b).abs() < 1e-10, "{a} against {b}");
        }
    }

    #[test]
    fn a_train_is_solved_piece_by_piece_as_whole() {
        // Four rigid rows a body and its couplers; nine a body with a compliance, more than it has freedoms.
        for (each, soft, reference) in [(4, 0.0, 6.0), (9, 0.05, SOFT)] {
            let (entries, m, pieces) = train(30, each, soft);
            let n = pieces.len();
            let free: Vec<usize> = (0..n).filter(|i| i % 7 != 3).collect();
            let f = free.len();
            let against = vec![reference; f];
            assert!(Plan::new(&Listed::new(Cow::Borrowed(&entries)), &pieces, &free, &against).is_some());
            let mut ours: Vec<f64> =
                free.iter().map(|&i| f64::from(u32::try_from(i * 37 % 11).unwrap()) - 5.0).collect();
            let mut whole = ours.clone();
            let matrix = Matrix::read(&[], &entries, n).in_pieces(&pieces);
            assert!(matrix.solve_among(&free, &mut ours, (&against, &mut Kept::default())));
            let mut sub: Vec<f64> =
                free.iter().flat_map(|&i| free.iter().map(move |&k| (i, k))).map(|(i, k)| at(&m, n, i, k)).collect();
            assert!(solve_symmetric(&mut sub, &mut whole, &against, f));
            let most = whole.iter().fold(0.0_f64, |a, b| a.max(b.abs()));
            for (a, b) in ours.iter().zip(&whole) {
                assert!((a - b).abs() < 1e-8 * most, "{a} against {b}");
            }
        }
    }

    #[test]
    fn rows_that_repeat_one_another_go_to_the_whole_solve() {
        // Seven rigid rows on a body of six freedoms.
        let (entries, _, pieces) = train(30, 7, 0.0);
        let free: Vec<usize> = (0..pieces.len()).collect();
        let against = vec![6.0; free.len()];
        let plan = Plan::new(&Listed::new(Cow::Borrowed(&entries)), &pieces, &free, &against).unwrap();
        assert!(plan.factorise(&Listed::new(Cow::Borrowed(&entries)), &free, &against, 1e-12).is_none());
    }

    #[test]
    fn a_rigid_coupler_does_not_wait_for_soft_rows() {
        let (entries, _, pieces) = train(30, 4, 0.1);
        let free: Vec<usize> = (0..pieces.len()).collect();
        let against: Vec<f64> = pieces.iter().map(|&p| if p == SHARED { 6.0 } else { SOFT }).collect();
        assert!(Plan::new(&Listed::new(Cow::Borrowed(&entries)), &pieces, &free, &against).is_none());
    }
}
