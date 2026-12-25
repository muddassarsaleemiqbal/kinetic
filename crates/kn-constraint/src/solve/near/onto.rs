//! Rows by the few coordinates they act on, for a solve of all of them at once (`stand.rs`).
//!
//! Twelve points of two soles are thirty-six rows, and all they can say to the person who stands on them is twelve numbers: the
//! impulse on each foot. With `C` the rows' directions on those coordinates and `Ŵ` what a unit impulse along each coordinate
//! gives them all (`block/contacts.rs`), the rows' own matrix is `C Ŵ Cᵀ`, thirty-six by thirty-six and of rank twelve, and
//! neither it nor its factorisation is needed. `Ŵ = L Lᵀ`, and each row is taken by its direction on what `L` makes of the
//! coordinates, `c = Lᵀ ĉ`: there the matrix of the coordinates is one, a push `λ` along a row is `f = λ c` and moves another by its own
//! `cᵀ f`. A row that pushes `λ = −s (v + cᵀ f)` against its compliance `1 / s` adds `−s c (v + cᵀ f)` to `f`, so
//! `(1 + K) f = −Σ s c v`, `K = Σ s c cᵀ` (the Woodbury identity: Golub and Van Loan, *Matrix Computations*, 4th ed., section
//! 2.1.4). Nothing here is ever singular, or near it: a deck on a slide, whose six coordinates move as one, has five that are
//! nothing in `L`, and the rows on them say nothing there (decisions §1387).
//!
//! A point that slides pushes along the ground by what it bears, which is not symmetric: `s μ d cᵀ`, `d` the way it pushes and `c` its
//! normal's direction. Those few are kept beside the symmetric part and taken in with its factor, by the same identity: two small
//! solves a point in place of an elimination of the whole.
//!
//! The coordinates go by sixes, a body's; rows that are a coordinate of their own share one, what is left of it standing idle.

mod blocks;

use crate::rows::{Row, Side};
pub(crate) use blocks::{EMPTY, Square};
use blocks::{back, factor, halved, through};

/// Six coordinates' numbers.
pub(crate) type Six = [f64; 6];

pub(crate) const NONE: Six = [0.0; 6];

/// Rows by the coordinates they act on.
#[derive(Clone, Debug, Default)]
pub(crate) struct Onto {
    /// How many sixes of coordinates.
    sixes: usize,
    /// The rows' directions on them, `Lᵀ ĉ`, a row after another.
    along: Vec<Six>,
    /// Where each row's begin in that, from which six they go, and up to which: from the first of its body's tree to its own.
    lines: Vec<(usize, usize, usize)>,
    /// How fast a unit impulse along each row moves it along itself.
    own: Vec<f64>,
}

/// The rows' compliances on the coordinates, `K = A + Σ aₚ cₚᵀ`: the lower triangle of its symmetric part `A`, and for each point that
/// slides what its normal's velocity makes of its friction, `aₚ`, six by six, and that normal's row.
#[derive(Clone, Debug, Default)]
pub(super) struct Gives {
    symmetric: Vec<Square>,
    pushes: Vec<Six>,
    normals: Vec<usize>,
}

/// The product of two sixes.
fn dot(a: &Six, b: &Six) -> f64 {
    let ([a, b, c, d, e, f], [u, v, w, x, y, z]) = (a, b);
    (a * u + b * v) + (c * w + d * x) + (e * y + f * z)
}

/// Adds `by` of `x` to `to`. Written out: the six are then added two at a time.
#[inline]
fn add(to: &mut Six, x: &Six, by: f64) {
    let ([a, b, c, d, e, f], [u, v, w, x, y, z]) = (to, x);
    *a += by * u;
    *b += by * v;
    *c += by * w;
    *d += by * x;
    *e += by * y;
    *f += by * z;
}

/// Adds `x yᵀ` to a square on the diagonal, two of its columns at a time as far as its lower triangle goes.
#[inline]
fn lower([a, b, c, d, e, f]: &mut Square, [r, s, t, u, v, w]: &Six, y: &Six) {
    let &[k, l, m, n, _, _] = y;
    for (to, x) in [(a, r), (b, s)] {
        to[0] += x * k;
        to[1] += x * l;
    }
    for (to, x) in [(c, t), (d, u)] {
        to[0] += x * k;
        to[1] += x * l;
        to[2] += x * m;
        to[3] += x * n;
    }
    add(e, y, *v);
    add(f, y, *w);
}

impl Onto {
    /// The `contacts` rows on the bodies `on` (tree, link) and then `held` rows that are a coordinate each, `w` the matrix of the sixes:
    /// first the bodies', which most rows are on, and then those of the `held`. A row then goes no further than its body's.
    pub(crate) fn new(contacts: &[Row], on: &[(usize, usize)], held: usize, w: Vec<Square>) -> Self {
        let sixes = on.len() + held.div_ceil(6);
        let half = halved(w, sixes);
        let rows = contacts.len() + held;
        let mut out =
            Self { sixes, along: Vec::with_capacity(rows * sixes), lines: Vec::with_capacity(rows), own: Vec::new() };
        // Which sixes a body's or a held one's goes to: none before those of its own tree.
        let goes = |six: usize| {
            let line = half.get(six * sixes..=six * sixes + six).unwrap_or(&[]);
            (line.iter().position(|l| *l != EMPTY).unwrap_or(six), line)
        };
        let mut last = 0;
        for row in contacts {
            let start = out.along.len();
            let (mut first, mut end) = (sixes, 0);
            for side in &row.sides {
                let Side::Body { tree, link, j, .. } = *side else { continue };
                if on.get(last) != Some(&(tree, link)) {
                    let Some(at) = on.iter().position(|&b| b == (tree, link)) else { continue };
                    last = at;
                }
                let part = [j.ang.x, j.ang.y, j.ang.z, j.lin.x, j.lin.y, j.lin.z];
                let (from, line) = goes(last);
                let line = line.get(from..).unwrap_or(&[]).iter().map(|l| through(&part, l));
                if first >= end {
                    // Its only side, as a rule.
                    (first, end) = (from, last + 1);
                    out.along.extend(line);
                    continue;
                }
                let (was, before) = (first, out.along.split_off(start));
                (first, end) = (first.min(from), end.max(last + 1));
                out.along.resize(start + end - first, NONE);
                let to = out.along.get_mut(start..).unwrap_or(&mut []);
                to.iter_mut().skip(was - first).zip(before).for_each(|(to, by)| add(to, &by, 1.0));
                to.iter_mut().skip(from - first).zip(line).for_each(|(to, by)| add(to, &by, 1.0));
            }
            out.lines.push((start, first.min(end), end));
        }
        for k in 0..held {
            let (first, line) = goes(on.len() + k / 6);
            out.lines.push((out.along.len(), first, on.len() + k / 6 + 1));
            out.along.extend(line.iter().skip(first).map(|l| l.get(k % 6).copied().unwrap_or(NONE)));
        }
        out.own = (0..out.lines.len()).map(|k| out.pair(k, k)).collect();
        out
    }

    /// Rows that are a coordinate each, of the matrix `w` of `n` rows.
    pub(super) fn plain(n: usize, w: &[f64]) -> Self {
        let sixes = n.div_ceil(6);
        let mut squares = vec![EMPTY; sixes * sixes];
        for (r, line) in w.chunks_exact(n.max(1)).enumerate() {
            for (c, x) in line.iter().enumerate() {
                let slot = squares.get_mut(r / 6 * sixes + c / 6).and_then(|s| s.get_mut(r % 6)?.get_mut(c % 6));
                if let Some(slot) = slot {
                    *slot = *x;
                }
            }
        }
        Self::new(&[], &[], n, squares)
    }

    /// How many sixes of coordinates.
    pub(super) const fn sixes(&self) -> usize {
        self.sixes
    }

    /// Row `k`'s direction, six by six, from the first it goes to, which that is, and as far as it goes.
    fn row(&self, k: usize) -> (usize, &[Six]) {
        let (start, first, end) = self.lines.get(k).copied().unwrap_or_default();
        (first, self.along.get(start..start + end - first).unwrap_or(&[]))
    }

    /// How fast a unit impulse along each row moves it along itself.
    pub(super) fn own(&self, k: usize) -> f64 {
        self.own.get(k).copied().unwrap_or_default()
    }

    /// How fast a unit impulse along row `a` moves row `b`.
    fn pair(&self, a: usize, b: usize) -> f64 {
        let ((from, a), (at, b)) = (self.row(a), self.row(b));
        let (a, b) = (a.iter().skip(at.saturating_sub(from)), b.iter().skip(from.saturating_sub(at)));
        a.zip(b).map(|(a, b)| dot(a, b)).sum()
    }

    /// The rows' own matrix, for whoever sweeps them one by one.
    pub(super) fn full(&self) -> Vec<f64> {
        let count = self.lines.len();
        (0..count).flat_map(|a| (0..count).map(move |b| self.pair(a, b))).collect()
    }

    /// Adds an impulse of `by` along row `k` to the coordinates' `f`.
    pub(super) fn push(&self, f: &mut [Six], k: usize, by: f64) {
        let (from, row) = self.row(k);
        f.iter_mut().skip(from).zip(row).for_each(|(f, j)| add(f, j, by));
    }

    /// How fast row `k` moves by the coordinates' impulse `f`.
    pub(super) fn read(&self, k: usize, f: &[Six]) -> f64 {
        let (from, row) = self.row(k);
        row.iter().zip(f.get(from..).unwrap_or(&[])).map(|(j, f)| dot(j, f)).sum()
    }

    /// Adds to each row's velocity what the coordinates' impulse `f` gives it.
    pub(super) fn read_all(&self, v: &mut [f64], f: &[Six]) {
        v.iter_mut().enumerate().for_each(|(k, v)| *v += self.read(k, f));
    }

    /// Nothing yet of the rows' compliances.
    pub(super) fn clear(&self, k: &mut Gives) {
        k.symmetric.clear();
        k.symmetric.resize(self.sixes * self.sixes, EMPTY);
        k.pushes.clear();
        k.normals.clear();
    }

    /// Adds `by a bᵀ` to the symmetric part of the rows' compliances `k`, `a` and `b` two rows' directions, where `by b aᵀ` is added too: to its
    /// lower triangle, which is all that is read of it.
    pub(super) fn outer(&self, k: &mut Gives, (a, b): (usize, usize), by: f64) {
        let ((from, a), (at, b)) = (self.row(a), self.row(b));
        for (i, x) in (from..).zip(a).skip(at.saturating_sub(from)) {
            let x = x.map(|x| by * x);
            let line = k.symmetric.get_mut(i * self.sixes + at..=i * self.sixes + i).unwrap_or(&mut []);
            let Some((own, before)) = line.split_last_mut() else { continue };
            for (square, y) in before.iter_mut().zip(b) {
                square.iter_mut().zip(x).for_each(|(to, x)| add(to, y, x));
            }
            if let Some(y) = b.get(i - at) {
                lower(own, &x, y);
            }
        }
    }

    /// Adds to the rows' compliances `k` a point's that slides, its friction rows `rows` pushing each by so much of its normal's
    /// velocity.
    pub(super) fn slide(&self, k: &mut Gives, normal: usize, rows: impl Iterator<Item = (usize, f64)>) {
        let from = k.pushes.len();
        k.pushes.resize(from + self.sixes, NONE);
        for (row, by) in rows {
            self.push(k.pushes.get_mut(from..).unwrap_or(&mut []), row, by);
        }
        k.normals.push(normal);
    }

    /// Solves in place for the coordinates' impulse where the rows' compliances `k` take back what `f` does, `(1 + k) f = f₀`; false
    /// where that is singular. `k` is written over.
    pub(super) fn solve(&self, k: &mut Gives, f: &mut [Six]) -> bool {
        for (i, line) in k.symmetric.chunks_exact_mut(self.sixes.max(1)).enumerate() {
            let own = line.get_mut(i).into_iter().flatten().enumerate();
            own.filter_map(|(r, row)| row.get_mut(r)).for_each(|x| *x += 1.0);
        }
        if !factor(&mut k.symmetric, self.sixes) {
            return false;
        }
        back(&k.symmetric, f);
        k.normals.is_empty() || self.slid(k, f)
    }

    /// Takes the sliding points of `k` into the answer `f` of its symmetric part, whose factor stands in it: `f − X (1 + Cᵀ X)⁻¹ Cᵀ f`, `X`
    /// what that part answers their pushes with.
    fn slid(&self, k: &mut Gives, f: &mut [Six]) -> bool {
        let Gives { symmetric, pushes, normals } = k;
        for push in pushes.chunks_exact_mut(self.sixes) {
            back(symmetric, push);
        }
        let sixes = normals.len().div_ceil(6);
        let (mut small, mut by) = (vec![NONE; 6 * sixes * sixes], vec![NONE; sixes]);
        for (r, row) in small.chunks_exact_mut(sixes).enumerate() {
            let row = row.as_flattened_mut();
            if let Some(&normal) = normals.get(r) {
                for (x, push) in row.iter_mut().zip(pushes.chunks_exact(self.sixes)) {
                    *x = self.read(normal, push);
                }
                if let Some(by) = by.as_flattened_mut().get_mut(r) {
                    *by = self.read(normal, f);
                }
            }
            if let Some(own) = row.get_mut(r) {
                *own += 1.0;
            }
        }
        if !eliminate(&mut small, &mut by) {
            return false;
        }
        for (push, by) in pushes.chunks_exact(self.sixes).zip(by.as_flattened()) {
            f.iter_mut().zip(push).for_each(|(f, x)| add(f, x, -by));
        }
        true
    }
}

/// Solves `a x = rhs` for `a` of as many rows as `rhs` has parts, by elimination with the largest pivot of each column (Golub and
/// Van Loan, section 3.4.1); false where it is singular.
fn eliminate(a: &mut [Six], rhs: &mut [Six]) -> bool {
    let sixes = rhs.len();
    let rhs = rhs.as_flattened_mut();
    let n = rhs.len();
    for c in 0..n {
        let (six, part) = (c / 6, c % 6);
        let mut best = (c, 0.0);
        for (i, row) in a.chunks_exact(sixes).enumerate().skip(c) {
            let size = row.get(six).and_then(|row| row.get(part)).map_or(0.0, |x| x.abs());
            if size > best.1 {
                best = (i, size);
            }
        }
        if best.1 <= 0.0 {
            return false;
        }
        let (done, rest) = a.split_at_mut((c + 1) * sixes);
        let Some(top) = done.get_mut(c * sixes..) else { return false };
        if best.0 != c {
            if let Some(row) = rest.get_mut((best.0 - c - 1) * sixes..(best.0 - c) * sixes) {
                top.swap_with_slice(row);
            }
            rhs.swap(c, best.0);
        }
        let top = top.get(six..).unwrap_or(&[]);
        let inverse = 1.0 / top.first().and_then(|top| top.get(part)).copied().unwrap_or(0.0);
        let at = rhs.get(c).copied().unwrap_or(0.0);
        for (row, b) in rest.chunks_exact_mut(sixes).zip(rhs.iter_mut().skip(c + 1)) {
            let row = row.get_mut(six..).unwrap_or(&mut []);
            let by = row.first().and_then(|row| row.get(part)).copied().unwrap_or(0.0) * inverse;
            if by != 0.0 {
                for (x, t) in row.iter_mut().zip(top) {
                    add(x, t, -by);
                }
                *b -= by * at;
            }
        }
    }
    for c in (0..n).rev() {
        let row = a.get(c * sixes..(c + 1) * sixes).unwrap_or(&[]).as_flattened();
        let known: f64 = row.iter().zip(rhs.iter()).skip(c + 1).map(|(a, x)| a * x).sum();
        let x = (rhs.get(c).copied().unwrap_or(0.0) - known) / row.get(c).copied().unwrap_or(1.0);
        if let Some(slot) = rhs.get_mut(c) {
            *slot = x;
        }
    }
    true
}

#[cfg(test)]
mod tests;
