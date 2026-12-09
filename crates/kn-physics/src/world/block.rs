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
use super::solve::Soft;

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

/// Solves `m x = rhs` in place (`rhs` becomes `x`) by Gaussian elimination with partial pivoting. `false` if `m` is
/// singular.
pub(super) fn solve_dense(m: &mut [f64], rhs: &mut [f64], n: usize) -> bool {
    for col in 0..n {
        let pivot =
            (col..n).fold(col, |best, r| if at(m, n, r, col).abs() > at(m, n, best, col).abs() { r } else { best });
        let p = at(m, n, pivot, col);
        if p.abs() < f64::MIN_POSITIVE * 1e10 || !p.is_finite() {
            return false;
        }
        if pivot != col {
            for k in 0..n {
                m.swap(pivot * n + k, col * n + k);
            }
            rhs.swap(pivot, col);
        }
        for r in col + 1..n {
            let f = at(m, n, r, col) / p;
            if f == 0.0 {
                continue;
            }
            for k in col..n {
                let v = at(m, n, r, k) - f * at(m, n, col, k);
                if let Some(slot) = m.get_mut(r * n + k) {
                    *slot = v;
                }
            }
            let v = rhs.get(r).copied().unwrap_or(0.0) - f * rhs.get(col).copied().unwrap_or(0.0);
            if let Some(slot) = rhs.get_mut(r) {
                *slot = v;
            }
        }
    }
    for col in (0..n).rev() {
        let mut v = rhs.get(col).copied().unwrap_or(0.0);
        for k in col + 1..n {
            v -= at(m, n, col, k) * rhs.get(k).copied().unwrap_or(0.0);
        }
        if let Some(slot) = rhs.get_mut(col) {
            *slot = v / at(m, n, col, col);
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

/// A row's terms for one solve: `w = r + Σ M x`, with `M = A + diag(ε)`, and the bounds on its impulse `x`.
#[derive(Clone, Copy, Debug)]
struct Terms {
    r: f64,
    eps: f64,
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
    fn terms(&self, row: &Row, h: f64, bias: bool, joint: Soft) -> Terms {
        let v = self.row_velocity(row);
        let soft_eps = |soft: Soft| {
            if soft.mass_scale > 0.0 && row.mass > 0.0 {
                soft.impulse_scale / (soft.mass_scale * row.mass)
            } else {
                0.0
            }
        };
        match row.kind {
            Kind::Equality { rigid } => {
                let (b, soft) = match (bias, rigid) {
                    (false, _) => (0.0, Soft::RIGID),
                    // Its position is projected exactly after each substep instead (see `World::project`).
                    (true, true) => (0.0, Soft::RIGID),
                    (true, false) => (joint.bias_rate * row.c, joint),
                };
                Terms { r: v + b, eps: soft_eps(soft), lo: f64::NEG_INFINITY, hi: f64::INFINITY }
            }
            // A hard stop: rigid, closing a gap at most to zero; an overlap is projected out (`World::project`).
            Kind::Limit => Terms { r: v + kn_math::det::max(row.c, 0.0) / h, eps: 0.0, lo: 0.0, hi: f64::INFINITY },
            Kind::Bounded { max } => Terms { r: v, eps: 0.0, lo: -max, hi: max },
            Kind::Normal { .. } | Kind::Friction { .. } => Terms { r: v, eps: 0.0, lo: 0.0, hi: 0.0 },
        }
    }

    /// Solves each block exactly and applies the change in its rows' impulses.
    pub(crate) fn solve_blocks(&mut self, rows: &mut [Row], blocks: &[Block], h: f64, bias: bool, joint: Soft) {
        for block in blocks {
            let n = block.rows.len();
            let terms: Vec<Terms> = block
                .rows
                .iter()
                .map(|&i| {
                    rows.get(i)
                        .map_or(Terms { r: 0.0, eps: 0.0, lo: 0.0, hi: 0.0 }, |row| self.terms(row, h, bias, joint))
                })
                .collect();
            let previous: Vec<f64> = block.rows.iter().map(|&i| rows.get(i).map_or(0.0, |r| r.lambda)).collect();
            // With x the new impulses: w = r + A (x − previous) + ε x = (r − A previous) + M x.
            let mut m = block.a.clone();
            let mut base = vec![0.0; n];
            for i in 0..n {
                let t = terms.get(i).copied();
                let diag = at(&block.a, n, i, i);
                if let Some(slot) = m.get_mut(i * n + i) {
                    *slot += t.map_or(0.0, |t| t.eps) + diag.abs() * REGULARISE;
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
        for (i, s) in state.iter().enumerate() {
            if let (State::Bound(b), Some(slot)) = (*s, x.get_mut(i)) {
                *slot = b;
            }
        }
        let f = free.len();
        let mut sub = vec![0.0; f * f];
        let mut rhs = vec![0.0; f];
        for (r, &i) in free.iter().enumerate() {
            let fixed: f64 =
                (0..n).filter(|k| !free.contains(k)).map(|k| at(m, n, i, k) * x.get(k).copied().unwrap_or(0.0)).sum();
            if let Some(slot) = rhs.get_mut(r) {
                *slot = -(base.get(i).copied().unwrap_or(0.0) + fixed);
            }
            for (c, &k) in free.iter().enumerate() {
                if let Some(slot) = sub.get_mut(r * f + c) {
                    *slot = at(m, n, i, k);
                }
            }
        }
        if !solve_dense(&mut sub, &mut rhs, f) {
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
