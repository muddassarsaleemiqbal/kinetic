//! Symmetric matrices in blocks of six by six: their Cholesky factor, and what it solves.
//!
//! A block's rows are of a size the compiler knows, so that each is worked on two numbers at a time and no index in it is asked for.
//! Of the factor `L` the blocks on the diagonal are kept as their inverses, which is all that is asked of them (Golub and Van Loan,
//! *Matrix Computations*, 4th ed., section 4.2.6, by blocks).

use super::{NONE, Six, add, dot};

/// Six rows of six.
pub(crate) type Square = [Six; 6];

/// A block of nothing.
pub(crate) const EMPTY: Square = [NONE; 6];

/// What must be left of a coordinate's own answer once those before it are held, of what it was, for a matrix not to be taken for
/// singular.
pub(super) const SINGULAR: f64 = 1e-12;

/// A block's columns as rows.
pub(super) fn turned(a: &Square) -> Square {
    let mut out = EMPTY;
    for (c, to) in out.iter_mut().enumerate() {
        for (to, row) in to.iter_mut().zip(a) {
            *to = row.get(c).copied().unwrap_or(0.0);
        }
    }
    out
}

/// `xᵀ a`.
#[inline]
pub(super) fn through(x: &Six, a: &Square) -> Six {
    let mut out = NONE;
    for (x, row) in x.iter().zip(a) {
        add(&mut out, row, *x);
    }
    out
}

/// Adds `by a b` to `to`.
fn add_product(to: &mut Square, a: &Square, b: &Square, by: f64) {
    for (to, a) in to.iter_mut().zip(a) {
        for (a, b) in a.iter().zip(b) {
            add(to, b, by * a);
        }
    }
}

/// The block in row `i` and column `l` of a matrix of `n` by `n`.
fn at(a: &[Square], n: usize, i: usize, l: usize) -> &Square {
    a.get(i * n + l).unwrap_or(&EMPTY)
}

/// The inverse of the lower triangular Cholesky factor of `a`, of which the lower triangle is read; none where `a` is not positive definite,
/// or next to it, `was` the diagonal it had before others were taken from it.
fn root(a: &Square, was: &Six) -> Option<Square> {
    // The factor, a row at a time, its diagonal's inverses in their places.
    let mut l = EMPTY;
    for r in 0..6 {
        let mut row = *a.get(r)?;
        for c in 0..r {
            let above = l.get(c)?;
            let known: f64 = row.iter().zip(above).take(c).map(|(a, b)| a * b).sum();
            let x = row.get_mut(c)?;
            *x = (*x - known) * above.get(c)?;
        }
        let known: f64 = row.iter().take(r).map(|x| x * x).sum();
        let x = row.get_mut(r)?;
        let left = *x - known;
        if left.is_nan() || left <= SINGULAR * was.get(r)? {
            return None;
        }
        *x = 1.0 / left.sqrt();
        *l.get_mut(r)? = row;
    }
    // And its inverse, a row at a time: `L X = 1`.
    let mut out = EMPTY;
    for r in 0..6 {
        let row = l.get(r)?;
        let mut sum = NONE;
        for (by, done) in row.iter().zip(&out).take(r) {
            add(&mut sum, done, -by);
        }
        *sum.get_mut(r)? += 1.0;
        let own = *row.get(r)?;
        *out.get_mut(r)? = sum.map(|x| x * own);
    }
    Some(out)
}

/// Makes the lower triangle of `a`, `n` by `n` blocks, its Cholesky factor, whose diagonal's blocks are inverted; false where `a` is not
/// positive definite, or next to it.
pub(super) fn factor(a: &mut [Square], n: usize) -> bool {
    let mut across = Vec::with_capacity(n);
    for j in 0..n {
        // What is left of column `j`, `Aᵢⱼ − Σ Lᵢₖ Lⱼₖᵀ`: the blocks before it in its row are the factor's by now.
        across.clear();
        let Some((row, below)) = a.get_mut(j * n..).and_then(|rest| rest.split_at_mut_checked(n)) else { return false };
        across.extend(row.iter().take(j).map(turned));
        let Some((before, [own, ..])) = row.split_at_mut_checked(j) else { return false };
        let was: Six = core::array::from_fn(|k| own.get(k).and_then(|row| row.get(k)).copied().unwrap_or(0.0));
        for (l, by) in before.iter().zip(&across) {
            add_product(own, l, by, -1.0);
        }
        let Some(inverse) = root(own, &was) else { return false };
        *own = inverse;
        let by = turned(own);
        for row in below.chunks_exact_mut(n) {
            let Some((before, [x, ..])) = row.split_at_mut_checked(j) else { return false };
            for (l, by) in before.iter().zip(&across) {
                add_product(x, l, by, -1.0);
            }
            let mut out = EMPTY;
            add_product(&mut out, x, &by, 1.0);
            *x = out;
        }
    }
    true
}

/// Solves `L Lᵀ x = f` for the factor of [`factor`], in place.
pub(super) fn back(l: &[Square], f: &mut [Six]) {
    let n = f.len();
    for i in 0..n {
        let Some((done, [x, ..])) = f.split_at_mut_checked(i) else { return };
        let mut left = *x;
        for (k, y) in done.iter().enumerate() {
            for (left, row) in left.iter_mut().zip(at(l, n, i, k)) {
                *left -= dot(row, y);
            }
        }
        *x = at(l, n, i, i).map(|row| dot(&row, &left));
    }
    for i in (0..n).rev() {
        let Some((before, [x, ..])) = f.split_at_mut_checked(i) else { return };
        *x = through(x, at(l, n, i, i));
        for (k, to) in before.iter_mut().enumerate() {
            let known = through(x, at(l, n, i, k));
            add(to, &known, -1.0);
        }
    }
}

/// The lower triangular factor `L` of a block, `a = L Lᵀ`, of which the lower triangle is read, its columns as rows, and what each is divided by:
/// nothing in the column of a coordinate that moves only as those before it do, `was` the diagonal it had before others were taken from it.
fn halved_block(a: &Square, was: &Six) -> (Square, Six) {
    // What is left of each column below the ones done, and those: of a symmetric block, the rows of the upper triangle.
    let (mut left, mut by) = (turned(a), NONE);
    let mut out = EMPTY;
    for c in 0..6 {
        let Some(mut row) = left.get(c).copied() else { break };
        row.iter_mut().take(c).for_each(|x| *x = 0.0);
        let (own, was) = (row.get(c).copied().unwrap_or(0.0), was.get(c).copied().unwrap_or(0.0));
        if own.is_nan() || own <= SINGULAR * was {
            continue;
        }
        let inverse = 1.0 / own.sqrt();
        let column = row.map(|x| x * inverse);
        for (left, x) in left.iter_mut().zip(&column).skip(c + 1) {
            add(left, &column, -x);
        }
        if let (Some(slot), Some(by)) = (out.get_mut(c), by.get_mut(c)) {
            (*slot, *by) = (column, inverse);
        }
    }
    (out, by)
}

/// `L` of `w = L Lᵀ`, `n` by `n` blocks, of which the lower triangle is read: nothing in the column of a coordinate that moves only as those
/// before it do, or not at all, for a `w` that is symmetric and takes no energy from anything. In place.
pub(super) fn halved(mut w: Vec<Square>, n: usize) -> Vec<Square> {
    let mut across = Vec::with_capacity(n);
    for j in 0..n {
        across.clear();
        let (above, rest) = w.split_at_mut(j * n);
        for row in above.chunks_exact_mut(n) {
            // Above the diagonal nothing.
            row.iter_mut().skip(j).take(1).for_each(|x| *x = EMPTY);
        }
        let Some((row, below)) = rest.split_at_mut_checked(n) else { break };
        across.extend(row.iter().take(j).map(turned));
        let Some((before, [own, ..])) = row.split_at_mut_checked(j) else { break };
        let was: Six = core::array::from_fn(|k| own.get(k).and_then(|row| row.get(k)).copied().unwrap_or(0.0));
        for (l, by) in before.iter().zip(&across) {
            add_product(own, l, by, -1.0);
        }
        let (columns, by) = halved_block(own, &was);
        *own = turned(&columns);
        for row in below.chunks_exact_mut(n) {
            let Some((before, [x, ..])) = row.split_at_mut_checked(j) else { break };
            for (l, by) in before.iter().zip(&across) {
                add_product(x, l, by, -1.0);
            }
            // `x Lᵀ = a`, a column after another.
            for a in x.iter_mut() {
                let mut left = *a;
                for (c, (column, by)) in columns.iter().zip(&by).enumerate() {
                    let to = left.get(c).map_or(0.0, |a| a * by);
                    add(&mut left, column, -to);
                    if let Some(slot) = a.get_mut(c) {
                        *slot = to;
                    }
                }
            }
        }
    }
    w
}
