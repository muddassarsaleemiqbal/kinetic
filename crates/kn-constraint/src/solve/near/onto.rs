//! Rows by the few coordinates they act on, for a solve of all of them at once (`stand.rs`).
//!
//! Twelve points of two soles are thirty-six rows, and all they can say to the person who stands on them is twelve numbers: the
//! impulse on each foot. With `C` the rows' directions on those coordinates and `Ŵ` what a unit impulse along each coordinate
//! gives them all (`block/contacts.rs`), the rows' own matrix is `C Ŵ Cᵀ`, thirty-six by thirty-six and of rank twelve, and
//! neither it nor its factorisation is needed: a row that pushes `λ = −s (v + cᵀ Ŵ f)` against its compliance `1 / s` adds
//! `−s c (v + cᵀ Ŵ f)` to the coordinates' impulse `f`, so `(I + K Ŵ) f = −Σ s c v`, `K = Σ s c cᵀ` (the Woodbury identity: Golub
//! and Van Loan, *Matrix Computations*, 4th ed., section 2.1.4), and the rows' impulses follow from the velocities it leaves.
//! Where no body is held still by what holds it, `Ŵ` has an inverse, found once a pass, and the velocities `u = Ŵ f` themselves are
//! asked for, `(Ŵ⁻¹ + K) u = −Σ s c v`: symmetric while no point slides, so a third of the work and no product before it.
//!
//! The coordinates go by sixes, a body's; rows that are a coordinate of their own share one, what is left of it standing idle.

use crate::rows::{Row, Side};

/// Six coordinates' numbers.
pub(super) type Six = [f64; 6];

pub(super) const NONE: Six = [0.0; 6];

/// Rows by the coordinates they act on, and those coordinates' matrix.
#[derive(Clone, Debug, Default)]
pub(crate) struct Onto {
    /// How many sixes of coordinates.
    sixes: usize,
    /// Each row's direction: which six it is on, and its parts there.
    along: Vec<(usize, Six)>,
    /// The few rows that are on two: the row, its other six, and its parts there; in the rows' order.
    others: Vec<(usize, usize, Six)>,
    /// `Ŵ`, a coordinate's row at a time, by sixes, and its inverse, if it has one.
    w: Vec<Six>,
    inverse: Option<Vec<Six>>,
    /// How fast a unit impulse along each row moves it along itself.
    own: Vec<f64>,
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

/// The unit six along its part `k`.
fn unit(k: usize) -> Six {
    let mut out = NONE;
    if let Some(x) = out.get_mut(k) {
        *x = 1.0;
    }
    out
}

impl Onto {
    /// The `contacts` rows on the bodies `on` (tree, link) and then `held` rows that are a coordinate each, `w` the matrix of those and
    /// of each body's six after them.
    pub(crate) fn new(contacts: &[Row], on: &[(usize, usize)], held: usize, w: &[f64]) -> Self {
        let mut out = Self::rows(contacts, on, held);
        // The coordinates of the rows that are one each, and then the bodies'.
        let (first, n) = (held.div_ceil(6), held + 6 * on.len());
        let given = |a: usize| if a < held { Some(a) } else { a.checked_sub(6 * first).map(|a| a + held) };
        out.w.reserve(6 * out.sixes * out.sixes);
        for r in 0..6 * out.sixes {
            let line = given(r).and_then(|r| w.get(r * n..(r + 1) * n)).unwrap_or(&[]);
            for six in 0..out.sixes {
                let at = |k: usize| given(6 * six + k).and_then(|c| line.get(c)).copied().unwrap_or(0.0);
                out.w.push([at(0), at(1), at(2), at(3), at(4), at(5)]);
            }
        }
        out.weigh();
        out
    }

    /// Those rows, without the matrix.
    fn rows(contacts: &[Row], on: &[(usize, usize)], held: usize) -> Self {
        let first = held.div_ceil(6);
        let mut out = Self { sixes: first + on.len(), ..Self::default() };
        out.along.reserve(contacts.len() + held);
        let mut last = 0;
        for (r, row) in contacts.iter().enumerate() {
            let mut own = None;
            for side in &row.sides {
                let Side::Body { tree, link, j, .. } = *side else { continue };
                if on.get(last) != Some(&(tree, link)) {
                    let Some(at) = on.iter().position(|&b| b == (tree, link)) else { continue };
                    last = at;
                }
                let part = [j.ang.x, j.ang.y, j.ang.z, j.lin.x, j.lin.y, j.lin.z];
                match own {
                    None => own = Some((first + last, part)),
                    Some(_) => out.others.push((r, first + last, part)),
                }
            }
            out.along.push(own.unwrap_or((0, NONE)));
        }
        out.along.extend((0..held).map(|k| (k / 6, unit(k % 6))));
        out
    }

    /// The `contacts` rows on the bodies `on`, whose sixes `w` is the matrix of.
    pub(crate) fn on_bodies(contacts: &[Row], on: &[(usize, usize)], w: Vec<Six>) -> Self {
        let mut out = Self { w, ..Self::rows(contacts, on, 0) };
        out.weigh();
        out.inverse = inverted(&out.w, out.sixes);
        out
    }

    /// Rows that are a coordinate each, of the matrix `w` of `n` rows.
    pub(super) fn plain(n: usize, w: &[f64]) -> Self {
        Self::new(&[], &[], n, w)
    }

    /// Finds what each row gives itself.
    fn weigh(&mut self) {
        self.own = (0..self.along.len()).map(|k| self.pair(k, k)).collect();
    }

    /// How many coordinates.
    pub(super) fn count(&self) -> usize {
        6 * self.sixes
    }

    /// Row `k`'s directions, on the one six or the few it is on.
    fn parts(&self, k: usize) -> impl Iterator<Item = (usize, &Six)> {
        let others = self.others.iter().filter(move |o| o.0 == k).map(|(_, at, j)| (*at, j));
        self.along.get(k).map(|(at, j)| (*at, j)).into_iter().chain(others)
    }

    /// How fast a unit impulse along each row moves it along itself.
    pub(super) fn own(&self, k: usize) -> f64 {
        self.own.get(k).copied().unwrap_or_default()
    }

    /// How fast a unit impulse along row `a` moves row `b`.
    fn pair(&self, a: usize, b: usize) -> f64 {
        let mut sum = 0.0;
        for (i, j) in self.parts(a) {
            for (l, k) in self.parts(b) {
                for (r, x) in j.iter().enumerate() {
                    sum += x * self.w.get((6 * i + r) * self.sixes + l).map_or(0.0, |w| dot(w, k));
                }
            }
        }
        sum
    }

    /// The rows' own matrix, for whoever sweeps them one by one.
    pub(super) fn full(&self) -> Vec<f64> {
        let count = self.along.len();
        let mut out = Vec::with_capacity(count * count);
        let (mut f, mut u) = (Vec::new(), Vec::new());
        for a in 0..count {
            f.clear();
            f.resize(self.sixes, NONE);
            self.push(&mut f, a, 1.0);
            self.gives(&f, &mut u);
            out.extend((0..count).map(|b| self.read(b, &u)));
        }
        out
    }

    /// Adds an impulse of `by` along row `k` to the coordinates' `f`.
    pub(super) fn push(&self, f: &mut [Six], k: usize, by: f64) {
        for (at, j) in self.parts(k) {
            if let Some(f) = f.get_mut(at) {
                add(f, j, by);
            }
        }
    }

    /// How fast row `k` moves where the coordinates move at `u`.
    pub(super) fn read(&self, k: usize, u: &[Six]) -> f64 {
        self.parts(k).map(|(at, j)| u.get(at).map_or(0.0, |u| dot(u, j))).sum()
    }

    /// Adds to each row's velocity what the coordinates' `u` gives it.
    pub(super) fn read_all(&self, v: &mut [f64], u: &[Six]) {
        for (v, (at, j)) in v.iter_mut().zip(&self.along) {
            *v += u.get(*at).map_or(0.0, |u| dot(u, j));
        }
        for (k, at, j) in &self.others {
            if let (Some(v), Some(u)) = (v.get_mut(*k), u.get(*at)) {
                *v += dot(u, j);
            }
        }
    }

    /// Adds `by a bᵀ` to the coordinates' matrix `k`, `a` and `b` two rows' directions.
    pub(super) fn outer(&self, k: &mut [Six], (a, b): (usize, usize), by: f64) {
        for (i, x) in self.parts(a) {
            for (l, y) in self.parts(b) {
                for (r, x) in x.iter().enumerate() {
                    if let Some(to) = k.get_mut((6 * i + r) * self.sixes + l) {
                        add(to, y, by * x);
                    }
                }
            }
        }
    }

    /// What the coordinates' impulses `f` give them, `Ŵ f`.
    pub(super) fn gives(&self, f: &[Six], u: &mut Vec<Six>) {
        u.clear();
        u.resize(self.sixes, NONE);
        for (row, by) in self.w.chunks_exact(self.sixes.max(1)).zip(f.as_flattened()).filter(|(_, by)| **by != 0.0) {
            for (u, w) in u.iter_mut().zip(row) {
                add(u, w, *by);
            }
        }
    }

    /// Solves for the velocities `u` that the coordinates' impulse `f` gives them where the rows' compliances `k` take back what they do,
    /// `u = Ŵ (f − k u)`, `k` symmetric or not; false where that is singular. `k`, `f` and `m` are written over.
    pub(super) fn solve(
        &self,
        (k, symmetric): (&mut [Six], bool),
        f: &mut [Six],
        (m, u): (&mut Vec<Six>, &mut Vec<Six>),
    ) -> bool {
        let Some(inverse) = &self.inverse else {
            self.against(k, m);
            if !eliminate(m, f) {
                return false;
            }
            self.gives(f, u);
            return true;
        };
        for (k, w) in k.iter_mut().zip(inverse) {
            add(k, w, 1.0);
        }
        if symmetric {
            if !factor(k, self.sixes) {
                return false;
            }
            back(k, f);
        } else if !eliminate(k, f) {
            return false;
        }
        u.clear();
        u.extend_from_slice(f);
        true
    }

    /// `I + K Ŵ` in `m`.
    fn against(&self, k: &[Six], m: &mut Vec<Six>) {
        let sixes = self.sixes.max(1);
        m.clear();
        m.resize(k.len(), NONE);
        for (i, (to, k)) in m.chunks_exact_mut(sixes).zip(k.chunks_exact(sixes)).enumerate() {
            for (k, w) in k.iter().zip(self.w.chunks_exact(6 * sixes)).filter(|(k, _)| **k != NONE) {
                for (row, by) in w.chunks_exact(sixes).zip(k) {
                    for (to, w) in to.iter_mut().zip(row) {
                        add(to, w, *by);
                    }
                }
            }
            if let Some(d) = to.get_mut(i / 6).and_then(|six| six.get_mut(i % 6)) {
                *d += 1.0;
            }
        }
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

/// Row `r` of the symmetric or triangular `a`, `sixes` sixes a row, up to its place `c`.
fn head(a: &[Six], sixes: usize, r: usize, c: usize) -> &[f64] {
    a.get(r * sixes..(r + 1) * sixes).and_then(|row| row.as_flattened().get(..c)).unwrap_or(&[])
}

/// The product of two runs of numbers, two at a time.
fn product(a: &[f64], b: &[f64]) -> f64 {
    let ((a, last), (b, end)) = (a.as_chunks::<2>(), b.as_chunks::<2>());
    let [x, y] = a.iter().zip(b).fold([0.0; 2], |[x, y], ([a, b], [c, d])| [x + a * c, y + b * d]);
    x + y + last.iter().zip(end).map(|(a, b)| a * b).sum::<f64>()
}

/// `a`'s lower triangle made its Cholesky factor, whose diagonal's inverses stand in its place (Golub and Van Loan, section 4.2); false
/// where `a` is not positive definite, or next to it.
fn factor(a: &mut [Six], sixes: usize) -> bool {
    let n = 6 * sixes;
    for r in 0..n {
        let (done, rest) = a.split_at_mut(r * sixes);
        let Some(row) = rest.get_mut(..sixes).map(<[Six]>::as_flattened_mut) else { return false };
        for c in 0..r {
            let (before, after) = row.split_at_mut(c);
            let (Some(x), Some(d)) = (after.first_mut(), done.get(c * sixes + c / 6).and_then(|six| six.get(c % 6)))
            else {
                return false;
            };
            *x = (*x - product(before, head(done, sixes, c, c))) * d;
        }
        let (before, after) = row.split_at_mut(r);
        let Some(x) = after.first_mut() else { return false };
        let left = *x - product(before, before);
        if left.is_nan() || left <= SINGULAR * *x {
            return false;
        }
        *x = 1.0 / left.sqrt();
    }
    true
}

/// What must be left of a coordinate's own answer once those before it are held, of what it was, for a matrix not to be taken for singular.
const SINGULAR: f64 = 1e-12;

/// Solves `L Lᵀ x = rhs` for the factor `l` of [`factor`], in place.
fn back(l: &[Six], rhs: &mut [Six]) {
    let sixes = rhs.len();
    let rhs = rhs.as_flattened_mut();
    for r in 0..rhs.len() {
        let line = head(l, sixes, r, r + 1);
        let (Some((d, line)), Some((before, x))) = (line.split_last(), rhs.split_at_mut_checked(r)) else { return };
        if let Some(x) = x.first_mut() {
            *x = (*x - product(line, before)) * d;
        }
    }
    for r in (0..rhs.len()).rev() {
        let line = head(l, sixes, r, r + 1);
        let (Some((d, line)), Some((before, x))) = (line.split_last(), rhs.split_at_mut_checked(r)) else { return };
        let Some(x) = x.first_mut() else { return };
        *x *= d;
        for (b, l) in before.iter_mut().zip(line) {
            *b -= l * *x;
        }
    }
}

/// The inverse of the symmetric positive `w`, `sixes` sixes a row, by Gauss and Jordan's steps in place, each coordinate its own pivot;
/// `None` where it has none.
fn inverted(w: &[Six], sixes: usize) -> Option<Vec<Six>> {
    let (mut out, mut top) = (w.to_vec(), vec![NONE; sixes]);
    let part = |row: &[Six], c: usize| row.get(c / 6).and_then(|six| six.get(c % 6)).copied().unwrap_or(0.0);
    let put = |row: &mut [Six], c: usize, x: f64| {
        if let Some(slot) = row.get_mut(c / 6).and_then(|six| six.get_mut(c % 6)) {
            *slot = x;
        }
    };
    for c in 0..6 * sixes {
        let (own, line) = (part(w.get(c * sixes..)?, c), out.get(c * sixes..(c + 1) * sixes)?);
        let left = part(line, c);
        if left.is_nan() || left <= SINGULAR * own {
            return None;
        }
        top.fill(NONE);
        for (top, line) in top.iter_mut().zip(line) {
            add(top, line, 1.0 / left);
        }
        put(&mut top, c, 1.0 / left);
        for (_, row) in out.chunks_exact_mut(sixes).enumerate().filter(|(r, _)| *r != c) {
            let by = part(row, c);
            put(row, c, 0.0);
            for (x, top) in row.iter_mut().zip(&top) {
                add(x, top, -by);
            }
        }
        out.get_mut(c * sixes..(c + 1) * sixes)?.copy_from_slice(&top);
    }
    Some(out)
}

#[cfg(test)]
mod tests;
