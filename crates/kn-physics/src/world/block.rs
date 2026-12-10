//! The joint rows (limits, dry friction, loop joints, ratio couplings) solved exactly, block by block.
//!
//! A gear train's rows link shafts whose reflected inertias differ by the square of each stage's ratio, so
//! Gauss-Seidel sweeps barely converge (a 27:1 train hitting its stop bounced off it instead of holding). The joint
//! rows are few, so each connected block is solved directly instead: its matrix `A = J M⁻¹ Jᵀ` comes from the trees'
//! exact impulse responses, and an active-set method (Nocedal & Wright, *Numerical Optimization*, 2nd ed.,
//! section 16.5) settles which limits push and which friction rows slip, each step a dense solve by Gaussian
//! elimination with partial pivoting (Golub & Van Loan, *Matrix Computations*, 4th ed., algorithm 3.4.1).

use super::World;
use super::rows::{Kind, Row, Side};

/// The most active-set changes per solve; a solve that has not settled by then keeps its last bounded answer.
const MAX_CHANGES: usize = 32;
/// Added to each diagonal, relative to it, so redundant rows (a closed loop of gears) stay solvable.
pub(super) const REGULARISE: f64 = 1e-10;

/// A connected group of joint rows and its dense `A` (row-major).
#[derive(Clone, Debug, Default)]
pub(crate) struct Block {
    pub(super) rows: Vec<usize>,
    pub(super) a: Vec<f64>,
}

/// A square matrix stored row-major, read without panicking.
pub(super) fn at(m: &[f64], n: usize, i: usize, j: usize) -> f64 {
    m.get(i * n + j).copied().unwrap_or(0.0)
}

/// Solves `m x = rhs` in place (`rhs` becomes `x`) by Gaussian elimination with partial pivoting. A column with no
/// pivot left (below 1e-9 of the largest diagonal) belongs to a row that depends on the others, such as a loop's
/// rows along directions the tree already holds: its unknown is set to zero and its equation dropped, so the
/// independent rows are still solved (rank-revealing elimination; Golub & Van Loan, *Matrix Computations*, 4th ed.,
/// section 5.4). `false` only if the matrix is not finite.
pub(super) fn solve_dense(m: &mut [f64], rhs: &mut [f64], n: usize) -> bool {
    let scale = (0..n).map(|i| at(m, n, i, i).abs()).fold(0.0, kn_math::det::max);
    let tiny = kn_math::det::max(scale * 1e-9, f64::MIN_POSITIVE * 1e10);
    let mut row = 0;
    let mut pivots: Vec<(usize, usize)> = Vec::new();
    for col in 0..n {
        if row == n {
            break;
        }
        let pivot =
            (row..n).fold(row, |best, r| if at(m, n, r, col).abs() > at(m, n, best, col).abs() { r } else { best });
        let p = at(m, n, pivot, col);
        if !p.is_finite() {
            return false;
        }
        if p.abs() < tiny {
            continue;
        }
        if pivot != row {
            let (top, bottom) = m.split_at_mut(pivot * n);
            if let (Some(a), Some(b)) = (top.get_mut(row * n..row * n + n), bottom.get_mut(..n)) {
                a.swap_with_slice(b);
            }
            rhs.swap(pivot, row);
        }
        // Row operations on whole slices, from the pivot column on (the columns before it are zero below `row`).
        let (top, bottom) = m.split_at_mut((row + 1) * n);
        let pivot_row = top.get(row * n + col..row * n + n).unwrap_or(&[]);
        let pivot_rhs = rhs.get(row).copied().unwrap_or(0.0);
        for (r, below) in bottom.chunks_exact_mut(n).enumerate() {
            let Some(target) = below.get_mut(col..) else { continue };
            let f = target.first().copied().unwrap_or(0.0) / p;
            if f == 0.0 {
                continue;
            }
            for (v, &q) in target.iter_mut().zip(pivot_row) {
                *v -= f * q;
            }
            if let Some(slot) = rhs.get_mut(row + 1 + r) {
                *slot -= f * pivot_rhs;
            }
        }
        pivots.push((row, col));
        row += 1;
    }
    // Back substitution; a dependent column's unknown stays zero, so it drops out of the sums.
    let mut x = vec![0.0; n];
    for &(r, col) in pivots.iter().rev() {
        let coefficients = m.get(r * n + col + 1..r * n + n).unwrap_or(&[]);
        let known = x.get(col + 1..).unwrap_or(&[]);
        let v = coefficients.iter().zip(known).fold(rhs.get(r).copied().unwrap_or(0.0), |v, (&c, &xk)| v - c * xk);
        if let Some(slot) = x.get_mut(col) {
            *slot = v / at(m, n, r, col);
        }
    }
    rhs.copy_from_slice(&x);
    true
}

/// Solves `m x = rhs` in place for a symmetric positive semidefinite `m` (row-major; only its lower triangle is
/// read) by the `L D Lᵀ` factorisation (Golub & Van Loan, *Matrix Computations*, 4th ed., algorithm 4.1.2): half
/// the work of Gaussian elimination, and stable without pivoting for such a matrix. A pivot below 1e-9 of the
/// largest diagonal belongs to a row that depends on those before it: its unknown is set to zero and its equation
/// dropped, as [`solve_dense`] does. `false` only if the matrix is not finite.
fn solve_symmetric(m: &mut [f64], rhs: &mut [f64], n: usize) -> bool {
    let scale = (0..n).map(|i| at(m, n, i, i).abs()).fold(0.0, kn_math::det::max);
    let tiny = kn_math::det::max(scale * 1e-9, f64::MIN_POSITIVE * 1e10);
    let mut d = vec![0.0; n];
    let mut column = vec![0.0; n];
    for j in 0..n {
        let dj = at(m, n, j, j);
        if !dj.is_finite() {
            return false;
        }
        if dj < tiny {
            continue;
        }
        if let Some(slot) = d.get_mut(j) {
            *slot = dj;
        }
        // Column j below the diagonal, before it is scaled into L, updates the trailing lower triangle.
        for i in j + 1..n {
            if let Some(slot) = column.get_mut(i) {
                *slot = at(m, n, i, j);
            }
        }
        for i in j + 1..n {
            let ci = column.get(i).copied().unwrap_or(0.0);
            if ci == 0.0 {
                continue;
            }
            let l = ci / dj;
            if let (Some(row), Some(col)) = (m.get_mut(i * n + j + 1..=i * n + i), column.get(j + 1..=i)) {
                for (v, &c) in row.iter_mut().zip(col) {
                    *v -= l * c;
                }
            }
            if let Some(slot) = m.get_mut(i * n + j) {
                *slot = l;
            }
        }
    }
    // L z = rhs, then x = D⁻¹ z, then Lᵀ x; a dropped row's unknown is zero and takes no part.
    for i in 0..n {
        let z: f64 = (0..i)
            .filter(|&k| d.get(k).is_some_and(|&dk| dk != 0.0))
            .map(|k| at(m, n, i, k) * rhs.get(k).copied().unwrap_or(0.0))
            .sum();
        if let Some(slot) = rhs.get_mut(i) {
            *slot -= z;
        }
    }
    for (x, &dk) in rhs.iter_mut().zip(&d) {
        *x = if dk != 0.0 { *x / dk } else { 0.0 };
    }
    for i in (0..n).rev() {
        if d.get(i).is_none_or(|&di| di == 0.0) {
            continue;
        }
        let known: f64 = (i + 1..n).map(|k| at(m, n, k, i) * rhs.get(k).copied().unwrap_or(0.0)).sum();
        if let Some(slot) = rhs.get_mut(i) {
            *slot -= known;
        }
    }
    true
}

/// Where a row stands in the active set.
#[derive(Clone, Copy, Debug, PartialEq)]
enum State {
    Free,
    /// Held at a bound (0 for a limit, `±max` for dry friction).
    Bound(f64),
}

/// A row's terms for one solve: `w = r + Σ A x`, and the bounds on its impulse `x`.
#[derive(Clone, Copy, Debug)]
struct Terms {
    r: f64,
    lo: f64,
    hi: f64,
}

impl World {
    /// Groups the joint rows (the first `count`) into blocks joined by shared trees and builds each block's `A`.
    pub(crate) fn joint_blocks(&mut self, rows: &[Row], count: usize) -> Vec<Block> {
        let trees_of = |row: &Row| -> Vec<usize> {
            row.sides
                .iter()
                .filter_map(|s| match *s {
                    Side::Body { tree, .. } | Side::Dof { tree, .. } => Some(tree),
                    Side::Still => None,
                })
                .collect()
        };
        // Union-find over rows through the trees they touch.
        let mut owner: Vec<usize> = (0..count).collect();
        let find = |owner: &mut Vec<usize>, mut i: usize| {
            while let Some(&p) = owner.get(i) {
                if p == i {
                    break;
                }
                i = p;
            }
            i
        };
        let mut first_row_of_tree = std::collections::BTreeMap::new();
        for (i, row) in rows.iter().take(count).enumerate() {
            for t in trees_of(row) {
                match first_row_of_tree.get(&t).copied() {
                    None => {
                        first_row_of_tree.insert(t, i);
                    }
                    Some(other) => {
                        let (ra, rb) = (find(&mut owner, i), find(&mut owner, other));
                        let (lo, hi) = if ra < rb { (ra, rb) } else { (rb, ra) };
                        if let Some(slot) = owner.get_mut(hi) {
                            *slot = lo;
                        }
                    }
                }
            }
        }
        let mut groups: std::collections::BTreeMap<usize, Vec<usize>> = std::collections::BTreeMap::new();
        for i in 0..count {
            let root = find(&mut owner, i);
            groups.entry(root).or_default().push(i);
        }
        groups.into_values().map(|members| self.block_matrix(rows, members)).collect()
    }

    /// A block's `A`: column `j` is every row's velocity change from a unit impulse on row `j`.
    fn block_matrix(&mut self, rows: &[Row], members: Vec<usize>) -> Block {
        let n = members.len();
        let mut a = vec![0.0; n * n];
        for (col, &rj) in members.iter().enumerate() {
            let Some(row_j) = rows.get(rj).copied() else { continue };
            for tree in Self::row_trees(&row_j).into_iter().flatten() {
                let (sources, k) = Self::sources(&row_j.sides, tree, 1.0);
                let Some(t) = self.trees.get_mut(tree) else { continue };
                t.propagate(sources.get(..k).unwrap_or(&[]));
                for (r, &ri) in members.iter().enumerate() {
                    let Some(row_i) = rows.get(ri) else { continue };
                    let dv: f64 = row_i
                        .sides
                        .iter()
                        .map(|s| match *s {
                            Side::Body { tree: tt, link, j } if tt == tree => {
                                t.links.get(link).map_or(0.0, |l| l.dyn_.dv.dot(j))
                            }
                            Side::Dof { tree: tt, link, j } if tt == tree => {
                                t.links.get(link).map_or(0.0, |l| l.dyn_.dqd.dot(j))
                            }
                            _ => 0.0,
                        })
                        .sum();
                    if let Some(slot) = a.get_mut(r * n + col) {
                        *slot += dv;
                    }
                }
            }
        }
        Block { rows: members, a }
    }

    /// A row's terms for this solve, from its kind, its velocity now and its impulse so far.
    fn terms(&self, row: &Row, h: f64) -> Terms {
        let v = self.row_velocity(row);
        match row.kind {
            // Rigid: its position is projected exactly after each substep instead (see `World::project`).
            Kind::Equality => Terms { r: v, lo: f64::NEG_INFINITY, hi: f64::INFINITY },
            // A hard stop: rigid, closing a gap at most to zero; an overlap is projected out (`World::project`).
            Kind::Limit => Terms { r: v + kn_math::det::max(row.c, 0.0) / h, lo: 0.0, hi: f64::INFINITY },
            Kind::Bounded { max } => Terms { r: v, lo: -max, hi: max },
            Kind::Normal { .. } | Kind::Friction { .. } => Terms { r: v, lo: 0.0, hi: 0.0 },
        }
    }

    /// Solves each block exactly and applies the change in its rows' impulses. With `touched` (each tree, whether
    /// a velocity on it changed since the last solve), a block on untouched trees keeps its answer.
    pub(crate) fn solve_blocks(&mut self, rows: &mut [Row], blocks: &[Block], h: f64, touched: Option<&[bool]>) {
        for block in blocks {
            if let Some(touched) = touched {
                let stale = block.rows.iter().filter_map(|&i| rows.get(i)).any(|row| {
                    Self::row_trees(row).into_iter().flatten().any(|t| touched.get(t).copied().unwrap_or(true))
                });
                if !stale {
                    continue;
                }
            }
            let n = block.rows.len();
            let terms: Vec<Terms> = block
                .rows
                .iter()
                .map(|&i| rows.get(i).map_or(Terms { r: 0.0, lo: 0.0, hi: 0.0 }, |row| self.terms(row, h)))
                .collect();
            let previous: Vec<f64> = block.rows.iter().map(|&i| rows.get(i).map_or(0.0, |r| r.lambda)).collect();
            // With x the new impulses: w = r + A (x − previous) = (r − A previous) + M x, M = A regularised.
            let mut m = block.a.clone();
            let mut base = vec![0.0; n];
            for i in 0..n {
                let t = terms.get(i).copied();
                let diag = at(&block.a, n, i, i);
                if let Some(slot) = m.get_mut(i * n + i) {
                    *slot += diag.abs() * REGULARISE;
                }
                let ap: f64 = (0..n).map(|k| at(&block.a, n, i, k) * previous.get(k).copied().unwrap_or(0.0)).sum();
                if let Some(slot) = base.get_mut(i) {
                    *slot = t.map_or(0.0, |t| t.r) - ap;
                }
            }
            let x = active_set(&m, &base, &terms, &previous, n);
            for (k, &ri) in block.rows.iter().enumerate() {
                let new = x.get(k).copied().unwrap_or(0.0);
                let Some(row) = rows.get_mut(ri) else { continue };
                let delta = new - row.lambda;
                row.lambda = new;
                let copy = *row;
                if delta != 0.0 {
                    self.apply_row(&copy, delta);
                }
            }
        }
    }
}

/// Finds impulses `x` within their bounds with `w = base + M x` zero on free rows and pushing outward at bounds.
fn active_set(m: &[f64], base: &[f64], terms: &[Terms], start: &[f64], n: usize) -> Vec<f64> {
    let mut state: Vec<State> = terms
        .iter()
        .zip(start)
        .map(|(t, &x0)| {
            if t.lo == t.hi {
                State::Bound(t.lo)
            } else if t.hi.is_finite() && x0 >= t.hi {
                // Warm start: dry friction that slipped last time most likely slips again.
                State::Bound(t.hi)
            } else if x0 > t.lo || t.lo == f64::NEG_INFINITY {
                State::Free
            } else {
                State::Bound(t.lo)
            }
        })
        .collect();
    let mut x = start.to_vec();
    for _ in 0..MAX_CHANGES {
        let free: Vec<usize> = (0..n).filter(|&i| state.get(i) == Some(&State::Free)).collect();
        let is_free: Vec<bool> = state.iter().map(|s| *s == State::Free).collect();
        for (i, s) in state.iter().enumerate() {
            if let (State::Bound(b), Some(slot)) = (*s, x.get_mut(i)) {
                *slot = b;
            }
        }
        let f = free.len();
        let mut sub = vec![0.0; f * f];
        let mut rhs = vec![0.0; f];
        for (r, &i) in free.iter().enumerate() {
            let fixed: f64 = (0..n)
                .filter(|&k| !is_free.get(k).copied().unwrap_or(false))
                .map(|k| at(m, n, i, k) * x.get(k).copied().unwrap_or(0.0))
                .sum();
            if let Some(slot) = rhs.get_mut(r) {
                *slot = -(base.get(i).copied().unwrap_or(0.0) + fixed);
            }
            for (c, &k) in free.iter().enumerate() {
                if let Some(slot) = sub.get_mut(r * f + c) {
                    *slot = at(m, n, i, k);
                }
            }
        }
        if !solve_symmetric(&mut sub, &mut rhs, f) {
            break;
        }
        for (r, &i) in free.iter().enumerate() {
            if let Some(slot) = x.get_mut(i) {
                *slot = rhs.get(r).copied().unwrap_or(0.0);
            }
        }
        // A free row past a bound goes to it; else a bound row that pulls inward is freed.
        let mut changed = false;
        for &i in &free {
            let (Some(t), Some(xi)) = (terms.get(i), x.get(i).copied()) else { continue };
            if xi < t.lo || xi > t.hi {
                if let Some(s) = state.get_mut(i) {
                    *s = State::Bound(if xi < t.lo { t.lo } else { t.hi });
                }
                changed = true;
            }
        }
        if !changed {
            for i in 0..n {
                let (Some(t), Some(State::Bound(b))) = (terms.get(i), state.get(i).copied()) else { continue };
                if t.lo == t.hi {
                    continue;
                }
                let w = base.get(i).copied().unwrap_or(0.0)
                    + (0..n).map(|k| at(m, n, i, k) * x.get(k).copied().unwrap_or(0.0)).sum::<f64>();
                // At the lower bound the row must push (w ≥ 0); at the upper bound, w ≤ 0.
                if (b == t.lo && w < 0.0) || (b == t.hi && w > 0.0) {
                    if let Some(s) = state.get_mut(i) {
                        *s = State::Free;
                    }
                    changed = true;
                }
            }
        }
        if !changed {
            break;
        }
    }
    x.iter().zip(terms).map(|(&xi, t)| kn_math::det::clamp(xi, t.lo, t.hi)).collect()
}
