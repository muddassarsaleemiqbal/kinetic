//! A frame's stiffness factorised front by front: `K = L Lᵀ`, node by node, the plate cut in halves again and again.
//!
//! A frame held at one node is symmetric and positive definite, so its factor is its Cholesky factor: half the entries and
//! half the work of an LU, and no pivoting (Golub & Van Loan, *Matrix Computations*, 4th ed., 2013, section 4.2). The
//! nodes are ordered by nested dissection (George, "Nested dissection of a regular finite element mesh", *SIAM J. Numer.
//! Anal.* 10(2), 1973): the frame is cut across its longest extent by a row of nodes that parts it in two, each half cut
//! again, and each cut eliminated after what it parts. The factor is then found by the multifrontal method (Duff and Reid,
//! "The multifrontal solution of indefinite sparse symmetric linear systems", *ACM Trans. Math. Softw.* 9(3), 1983; Liu,
//! "The multifrontal method for sparse matrix solution: theory and practice", *SIAM Review* 34(1), 1992): each cut's
//! columns with everything they reach are one dense lower triangle, a front, so the arithmetic runs down columns that lie
//! together in memory, and the two sides of a cut share nothing until it is reached, so they are factorised side by side.
//! Each front adds up its own beams and then its two sides in one fixed order: the factor is the same bit for bit however
//! the threads run.
//!
//! A chassis of 70 × 19 parts took 85 ms by a row-by-row sparse LU, its order included, and the step after a weld line
//! breaks waits for its frame (decisions §99, §1351).

use kn_math::DVec3;
use kn_sparse::SolveError;

use super::Blocks;

/// Unknowns a node has.
const PER_NODE: usize = 6;
/// A part of the frame of this many nodes or fewer is not cut again: its columns are one dense front.
const LEAF: usize = 3;
/// Columns factorised together before what is right of them is brought up to date.
const PANEL: usize = 24;
/// Columns subtracted together from one: each reads and writes it once.
const AT_ONCE: usize = 8;
/// Nodes a side of a cut has at least for the two sides to be worth a thread each: a chassis's are, and theirs.
const APART: usize = 300;

/// A stiffness between two nodes, in its symmetric place: `at` is `(row's node, column's node)`.
pub(super) type Entry = ((usize, usize), Blocks);

/// One cut, or a part that is not cut again: its nodes, eliminated together, and the later ones they reach.
#[derive(Clone, Debug)]
struct Front {
    /// Its own nodes, then the later ones, each in the order they are eliminated in.
    nodes: Vec<usize>,
    /// How many are its own.
    own: usize,
    /// Its own columns of `L`, one after another, each from the front's first row: `6 nodes.len()` rows.
    l: Vec<f64>,
    /// The fronts of its sides.
    sides: Vec<usize>,
    /// How many fronts it and all below it are: they stand together, it the last.
    span: usize,
    /// How many nodes they eliminate.
    below: usize,
}

/// The factor of a frame of `n` free nodes.
#[derive(Clone, Debug)]
pub(super) struct Factor {
    n: usize,
    /// Each after its sides.
    fronts: Vec<Front>,
}

/// What a front leaves its cut to eliminate: a dense lower triangle over `nodes`' unknowns, column by column.
struct Left {
    nodes: Vec<usize>,
    v: Vec<f64>,
}

impl Factor {
    /// The factor of the stiffness that `entries` add up to, over nodes at `at`; each entry is given once, on the diagonal
    /// or on either side of it.
    pub(super) fn new(at: &[DVec3], entries: &[Entry]) -> Result<Self, SolveError> {
        let n = at.len();
        let mut joined: Vec<Vec<usize>> = vec![Vec::new(); n];
        for &((p, q), _) in entries {
            if p != q {
                for (a, b) in [(p, q), (q, p)] {
                    joined.get_mut(a).ok_or(SolveError::InvalidInput)?.push(b);
                }
            }
        }
        for j in &mut joined {
            j.sort_unstable();
            j.dedup();
        }
        let mut cut = Cut {
            at,
            joined: &joined,
            side: vec![0; n],
            tag: 0,
            place: vec![usize::MAX; n],
            placed: 0,
            fronts: Vec::new(),
        };
        cut.part((0..n).collect());
        cut.reach();
        let Cut { place, mut fronts, .. } = cut;
        // Each entry goes to the front that eliminates the first of its two nodes.
        let mut home = vec![0_usize; n];
        for (f, front) in fronts.iter().enumerate() {
            for &i in front.nodes.iter().take(front.own) {
                if let Some(h) = home.get_mut(i) {
                    *h = f;
                }
            }
        }
        let first = |i: usize| place.get(i).copied().unwrap_or(usize::MAX);
        let mut mine: Vec<Vec<usize>> = vec![Vec::new(); fronts.len()];
        for (k, &((p, q), _)) in entries.iter().enumerate() {
            let one = if first(p) <= first(q) { p } else { q };
            if let Some(m) = home.get(one).and_then(|&h| mine.get_mut(h)) {
                m.push(k);
            }
        }
        factorise(&mut fronts, 0, &Work { mine: &mine, entries, place: &place })?;
        Ok(Self { n, fronts })
    }

    /// Entries stored.
    pub(super) fn stored(&self) -> usize {
        self.fronts.iter().map(|f| f.l.len()).sum()
    }

    /// Solves `K x = b` in place for `S` right-hand sides together, `b[6 i + c]` node `i`'s unknown `c`; `y` is scratch.
    pub(super) fn solve_block<const S: usize>(&self, b: &mut [[f64; S]], y: &mut Vec<[f64; S]>) {
        if b.len() < PER_NODE * self.n {
            return;
        }
        for f in &self.fronts {
            f.gather(b, y);
            let (own, rest) = y.split_at_mut(PER_NODE * f.own);
            f.columns().enumerate().for_each(|(j, col)| {
                let (done, below) = own.split_at_mut((j + 1).min(PER_NODE * f.own));
                let Some(x) = done.last_mut() else { return };
                let Some((inv, col)) = col.get(j..).and_then(<[f64]>::split_first) else { return };
                x.iter_mut().for_each(|x| *x *= inv);
                let x = *x;
                let (near, far) = col.split_at(below.len().min(col.len()));
                for (y, &l) in below.iter_mut().zip(near).chain(rest.iter_mut().zip(far)) {
                    y.iter_mut().zip(&x).for_each(|(y, x)| *y -= l * x);
                }
            });
            f.scatter(y, b, f.nodes.len());
        }
        for f in self.fronts.iter().rev() {
            f.gather(b, y);
            let width = PER_NODE * f.own;
            for (j, col) in f.columns().enumerate().collect::<Vec<_>>().into_iter().rev() {
                let Some((head, below)) = y.split_at_mut_checked((j + 1).min(width)) else { continue };
                let Some(x) = head.last_mut() else { continue };
                let Some((inv, col)) = col.get(j..).and_then(<[f64]>::split_first) else { continue };
                let mut sum = *x;
                for (y, &l) in below.iter().zip(col) {
                    sum.iter_mut().zip(y).for_each(|(s, y)| *s -= l * y);
                }
                *x = sum.map(|s| s * inv);
            }
            f.scatter(y, b, f.own);
        }
    }
}

impl Front {
    /// Its own columns of `L`, each from the front's first row (the diagonal inverted).
    fn columns(&self) -> impl Iterator<Item = &[f64]> {
        self.l.chunks_exact((PER_NODE * self.nodes.len()).max(1))
    }

    fn gather<const S: usize>(&self, b: &[[f64; S]], y: &mut Vec<[f64; S]>) {
        y.clear();
        for &i in &self.nodes {
            y.extend_from_slice(b.get(PER_NODE * i..PER_NODE * (i + 1)).unwrap_or(&[[0.0; S]; PER_NODE]));
        }
    }

    /// Writes the first `nodes` of them back.
    fn scatter<const S: usize>(&self, y: &[[f64; S]], b: &mut [[f64; S]], nodes: usize) {
        for (&i, y) in self.nodes.iter().zip(y.as_chunks::<PER_NODE>().0).take(nodes) {
            if let Some(b) = b.get_mut(PER_NODE * i..PER_NODE * (i + 1)) {
                b.copy_from_slice(y);
            }
        }
    }
}

/// The frame while it is cut.
struct Cut<'a> {
    at: &'a [DVec3],
    joined: &'a [Vec<usize>],
    /// Which side of the last cut that reached it each node is on, numbered afresh for each side.
    side: Vec<usize>,
    tag: usize,
    /// Each node's place in the order of elimination, and how many have one.
    place: Vec<usize>,
    placed: usize,
    fronts: Vec<Front>,
}

impl Cut<'_> {
    /// Orders `nodes`, each side before its cut, and returns their front, the last to be eliminated.
    fn part(&mut self, mut nodes: Vec<usize>) -> Option<usize> {
        if nodes.is_empty() {
            return None;
        }
        if nodes.len() <= LEAF {
            return Some(self.front(nodes, Vec::new()));
        }
        // Across the longest extent, at the middle node; equals by their number.
        let (lo, hi) = nodes
            .iter()
            .filter_map(|&i| self.at.get(i))
            .fold((DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)), |(lo, hi), &p| {
                (lo.min(p), hi.max(p))
            });
        let size = hi - lo;
        let along = |p: DVec3| {
            if size.x >= size.y && size.x >= size.z {
                p.x
            } else if size.y >= size.z {
                p.y
            } else {
                p.z
            }
        };
        let key = |i: usize| self.at.get(i).map_or(0.0, |&p| along(p));
        nodes.sort_by(|&a, &b| key(a).total_cmp(&key(b)).then(a.cmp(&b)));
        let high = nodes.split_off(nodes.len() / 2);
        self.tag += 1;
        let tag = self.tag;
        for &i in &high {
            if let Some(s) = self.side.get_mut(i) {
                *s = tag;
            }
        }
        // The low side's nodes that a beam joins to the high side are the cut.
        let reaches = |i: usize| self.joined.get(i).into_iter().flatten().any(|&j| self.side.get(j) == Some(&tag));
        let (own, low): (Vec<usize>, Vec<usize>) = nodes.iter().partition(|&&i| reaches(i));
        let sides: Vec<usize> = [low, high].into_iter().filter_map(|s| self.part(s)).collect();
        if own.is_empty() {
            // Two parts no beam joins: one takes the other for a side of its own.
            let (&first, &last) = (sides.first()?, sides.last()?);
            let (span, below) = self.fronts.get(first).map(|f| (f.span, f.below))?;
            if first != last
                && let Some(f) = self.fronts.get_mut(last)
            {
                f.sides.push(first);
                f.span += span;
                f.below += below;
            }
            return Some(last);
        }
        Some(self.front(own, sides))
    }

    /// The front that eliminates `own` after `sides`.
    fn front(&mut self, own: Vec<usize>, sides: Vec<usize>) -> usize {
        for &i in &own {
            if let Some(p) = self.place.get_mut(i) {
                *p = self.placed;
            }
            self.placed += 1;
        }
        let of = |get: fn(&Front) -> usize| sides.iter().filter_map(|&s| self.fronts.get(s)).map(get).sum::<usize>();
        let (span, below) = (1 + of(|f| f.span), own.len() + of(|f| f.below));
        self.fronts.push(Front { own: own.len(), nodes: own, l: Vec::new(), sides, span, below });
        self.fronts.len() - 1
    }

    /// Gives each front the later nodes it reaches: those a beam joins to its own, and those its sides reach past it.
    fn reach(&mut self) {
        for f in 0..self.fronts.len() {
            let (before, rest) = self.fronts.split_at_mut(f);
            let Some(front) = rest.first_mut() else { continue };
            let place = |i: usize| self.place.get(i).copied().unwrap_or(0);
            let last = front.nodes.last().map_or(0, |&i| place(i));
            let joined = front.nodes.iter().filter_map(|&i| self.joined.get(i)).flatten().copied();
            let passed =
                front.sides.iter().filter_map(|&s| before.get(s)).flat_map(|s| s.nodes.iter().skip(s.own).copied());
            let mut later: Vec<usize> = joined.chain(passed).filter(|&i| place(i) > last).collect();
            later.sort_unstable_by_key(|&i| place(i));
            later.dedup();
            front.nodes.extend(later);
        }
    }
}

/// What every front is put together from.
struct Work<'a> {
    /// Each front's entries, in order.
    mine: &'a [Vec<usize>],
    entries: &'a [Entry],
    place: &'a [usize],
}

/// Factorises the last of `fronts` (the first of them front number `base`), after all below it, which are the others.
fn factorise(fronts: &mut [Front], base: usize, work: &Work<'_>) -> Result<Left, SolveError> {
    let Some((front, mut rest)) = fronts.split_last_mut() else { return Ok(Left { nodes: Vec::new(), v: Vec::new() }) };
    let number = base + rest.len();
    // Its sides' fronts, the last first: they stand one side after another.
    let mut order = front.sides.clone();
    order.sort_unstable_by(|a, b| b.cmp(a));
    let mut sides: Vec<(&mut [Front], usize)> = Vec::with_capacity(order.len());
    for s in order {
        let span = s.checked_sub(base).and_then(|s| rest.get(s)).map_or(0, |f| f.span);
        let (before, side) = rest.split_at_mut(rest.len().saturating_sub(span));
        sides.push((side, base + before.len()));
        rest = before;
    }
    let big = |s: &(&mut [Front], usize)| s.0.last().is_some_and(|f| f.below >= APART);
    let left: Vec<Left> = match sides.as_mut_slice() {
        [a, b] if big(a) && big(b) => {
            // A thread of its own, not the pool's: a pool's worker that waits here for the other side takes up other work
            // meanwhile, and that can be the very step that waits for this frame.
            let (x, y) = std::thread::scope(|threads| {
                let x = threads.spawn(|| factorise(a.0, a.1, work));
                let y = factorise(b.0, b.1, work);
                (x.join().unwrap_or(Err(SolveError::Singular)), y)
            });
            vec![x?, y?]
        }
        all => all.iter_mut().map(|(s, base)| factorise(s, *base, work)).collect::<Result<_, _>>()?,
    };
    let height = PER_NODE * front.nodes.len();
    let width = PER_NODE * front.own;
    let mut v = vec![0.0; height * height];
    let place = |i: usize| work.place.get(i).copied().unwrap_or(0);
    let local = |i: usize| front.nodes.binary_search_by_key(&place(i), |&j| place(j)).unwrap_or(0);
    for &((p, q), k) in work.mine.get(number).into_iter().flatten().filter_map(|&e| work.entries.get(e)) {
        let (lp, lq) = (local(p), local(q));
        // Below the diagonal: the entry on the other side of it is its transpose.
        let (row, col, k) = if lp >= lq { (lp, lq, k) } else { (lq, lp, flipped(k)) };
        for (half, blocks) in k.iter().enumerate() {
            for (across, block) in blocks.iter().enumerate() {
                for (j, column) in block.to_cols_array_2d().iter().enumerate() {
                    let at = (PER_NODE * col + 3 * across + j) * height + PER_NODE * row + 3 * half;
                    add(v.get_mut(at..at + 3).unwrap_or(&mut []), column);
                }
            }
        }
    }
    for l in &left {
        let to: Vec<usize> = l.nodes.iter().map(|&i| PER_NODE * local(i)).collect();
        let tall = PER_NODE * to.len();
        for (j, column) in l.v.chunks_exact(tall.max(1)).enumerate() {
            let Some(&col) = to.get(j / PER_NODE) else { continue };
            let start = (col + j % PER_NODE) * height;
            let Some(out) = v.get_mut(start..start + height) else { continue };
            for (&row, part) in to.iter().zip(column.as_chunks::<PER_NODE>().0).skip(j / PER_NODE) {
                add(out.get_mut(row..row + PER_NODE).unwrap_or(&mut []), part);
            }
        }
    }
    drop(left);
    eliminate(&mut v, height, width)?;
    let rest = height - width;
    let mut out = Vec::with_capacity(rest * rest);
    for column in v.chunks_exact(height.max(1)).skip(width) {
        out.extend_from_slice(column.get(width..).unwrap_or(&[]));
    }
    v.truncate(width * height);
    v.shrink_to_fit();
    front.l = v;
    Ok(Left { nodes: front.nodes.get(front.own..).unwrap_or(&[]).to_vec(), v: out })
}

/// `kᵀ` in blocks.
fn flipped([[ff, fm], [mf, mm]]: Blocks) -> Blocks {
    [[ff.transpose(), mf.transpose()], [fm.transpose(), mm.transpose()]]
}

fn add(to: &mut [f64], v: &[f64]) {
    to.iter_mut().zip(v).for_each(|(t, v)| *t += v);
}

/// Eliminates the first `width` columns of the dense symmetric matrix `v`, `height` a side, of which the lower triangle is
/// read: they become `L`'s, their diagonal inverted, and the rest is brought up to date. A panel of columns at a time, all
/// that is right of it after it (the right-looking blocked form: Golub & Van Loan, section 4.2.6).
fn eliminate(v: &mut [f64], height: usize, width: usize) -> Result<(), SolveError> {
    let mut start = 0;
    while start < width {
        let end = (start + PANEL).min(width);
        let (panel, right) = v.split_at_mut(end * height);
        let panel = panel.get_mut(start * height..).unwrap_or(&mut []);
        for j in start..end {
            let (done, rest) = panel.split_at_mut((j - start) * height);
            let Some(column) = rest.get_mut(..height) else { return Err(SolveError::InvalidInput) };
            subtract(column, done, height, j);
            let below = column.get_mut(j..).unwrap_or(&mut []);
            let pivot = below.first().copied().unwrap_or(0.0);
            if !(pivot > 0.0 && pivot.is_finite()) {
                return Err(SolveError::Singular);
            }
            let inverse = 1.0 / pivot.sqrt();
            below.iter_mut().for_each(|x| *x *= inverse);
            if let Some(d) = below.first_mut() {
                *d = inverse;
            }
        }
        let panel = &*panel;
        for (k, column) in right.chunks_exact_mut(height.max(1)).enumerate() {
            subtract(column, panel, height, end + k);
        }
        start = end;
    }
    Ok(())
}

/// Takes from `column`, column `j` of the matrix, what the eliminated columns `done` put on it, from its diagonal down.
fn subtract(column: &mut [f64], done: &[f64], height: usize, j: usize) {
    let Some(y) = column.get_mut(j..) else { return };
    let mut groups = done.chunks_exact(AT_ONCE * height.max(1));
    for group in &mut groups {
        let mut columns = group.chunks_exact(height.max(1)).map(|c| c.get(j..).unwrap_or(&[]));
        let x: [&[f64]; AT_ONCE] = core::array::from_fn(|_| columns.next().unwrap_or(&[]));
        let [f0, f1, f2, f3, f4, f5, f6, f7] = x.map(|x| x.first().copied().unwrap_or(0.0));
        let [x0, x1, x2, x3, x4, x5, x6, x7] = x;
        let near = x0.iter().zip(x1).zip(x2.iter().zip(x3));
        let far = x4.iter().zip(x5).zip(x6.iter().zip(x7));
        for (y, (((a0, a1), (a2, a3)), ((a4, a5), (a6, a7)))) in y.iter_mut().zip(near.zip(far)) {
            *y -= ((a0 * f0 + a1 * f1) + (a2 * f2 + a3 * f3)) + ((a4 * f4 + a5 * f5) + (a6 * f6 + a7 * f7));
        }
    }
    for x in groups.remainder().chunks_exact(height.max(1)) {
        let x = x.get(j..).unwrap_or(&[]);
        let f = x.first().copied().unwrap_or(0.0);
        y.iter_mut().zip(x).for_each(|(y, x)| *y -= x * f);
    }
}

#[cfg(test)]
mod tests;
