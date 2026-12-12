//! The joint rows (limits, dry friction, loop joints, ratio couplings) solved exactly, block by block.
//!
//! A gear train's rows link shafts whose reflected inertias differ by the square of each stage's ratio, so
//! Gauss-Seidel sweeps barely converge (a 27:1 train hitting its stop bounced off it instead of holding). The joint
//! rows are few, so each connected block is solved directly instead: its matrix `A = J M⁻¹ Jᵀ` comes from the trees'
//! exact impulse responses, and an active-set method (Nocedal & Wright, *Numerical Optimization*, 2nd ed.,
//! section 16.5) settles which limits push and which friction rows slip, each step a dense `L D Lᵀ` solve (Golub & Van
//! Loan, *Matrix Computations*, 4th ed., algorithm 4.1.2).

use super::dense::{at, solve_symmetric};
use super::rows::{Kind, Row, Side, row_trees, sources};
use crate::part::Part;

mod branch;
mod reduce;
mod tie;

pub use reduce::Reduced;

/// The most active-set changes per solve; a solve that has not settled by then keeps its last bounded answer.
const MAX_CHANGES: usize = 32;
/// Added to each diagonal, relative to it, so redundant rows (a closed loop of gears) stay solvable.
pub(super) const REGULARISE: f64 = 1e-10;

/// A connected group of joint rows, its dense `A` (row-major), and each row's diagonal with its bodies free (what a
/// row's pivot is measured against to find whether it is dependent, `dense.rs`).
#[derive(Clone, Debug, Default)]
pub struct Block {
    pub(super) rows: Vec<usize>,
    pub(super) a: Vec<f64>,
    pub(super) free: Vec<f64>,
    /// Its equality rows factorised for the substep, if it has any (`reduce.rs`).
    pub(super) reduced: Option<Reduced>,
}

/// Where a row stands in the active set.
#[derive(Clone, Copy, Debug, PartialEq)]
enum State {
    Free,
    /// Held at a bound (0 for a limit, `±max` for dry friction).
    Bound(f64),
}

/// A row's terms for one solve: `w = r + Σ A x + soft x`, and the bounds on its impulse `x`.
#[derive(Clone, Copy, Debug)]
struct Terms {
    r: f64,
    lo: f64,
    hi: f64,
    /// A rope span's compliance `γ`, added to its diagonal (0 for a rigid row).
    soft: f64,
}

impl Part<'_> {
    /// Groups the joint rows (the first `count`) into blocks joined by the trees' branches they share
    /// (`branch.rs`) and builds each block's `A`.
    pub(crate) fn joint_blocks(&mut self, rows: &[Row], count: usize) -> Vec<Block> {
        // Sets of rows through the keys they stand on.
        let mut owner = kn_math::UnionFind::new(count);
        let mut cache = std::collections::BTreeMap::new();
        let mut first_row_of_key = std::collections::BTreeMap::new();
        for (i, row) in rows.iter().take(count).enumerate() {
            for key in self.row_keys(row, self.branches, &mut cache) {
                match first_row_of_key.get(&key).copied() {
                    None => {
                        first_row_of_key.insert(key, i);
                    }
                    Some(other) => {
                        owner.join(i, other);
                    }
                }
            }
        }
        let mut groups: std::collections::BTreeMap<usize, Vec<usize>> = std::collections::BTreeMap::new();
        for i in 0..count {
            groups.entry(owner.find(i)).or_default().push(i);
        }
        let blocks: Vec<Block> = groups
            .into_values()
            .map(|members| kn_body::profile::phase("blk.matrix", || self.block_matrix(rows, members)))
            .collect();
        if kn_body::profile::ENABLED {
            count_blocks(&blocks, rows.len().saturating_sub(count));
        }
        blocks
    }

    /// A block's `A`: column `j` is every row's velocity change from a unit impulse on row `j`, each response taken
    /// over the links on the block's rows' paths to the root alone (`kn-articulation`, `sparse.rs`).
    fn block_matrix(&mut self, rows: &[Row], members: Vec<usize>) -> Block {
        let n = members.len();
        let mut a = vec![0.0; n * n];
        let mut trees: Vec<usize> =
            members.iter().filter_map(|&r| rows.get(r)).flat_map(|r| row_trees(r).into_iter().flatten()).collect();
        trees.sort_unstable();
        trees.dedup();
        let mut spans: Vec<Vec<usize>> = Vec::with_capacity(trees.len());
        for &tree in &trees {
            let links = members.iter().filter_map(|&r| rows.get(r)).flat_map(|r| {
                r.sides.iter().filter_map(move |s| match *s {
                    Side::Body { tree: t, link, .. } | Side::Dof { tree: t, link, .. } if t == tree => Some(link),
                    _ => None,
                })
            });
            let mut span = Vec::new();
            if let Some(t) = self.trees.get_mut(tree) {
                t.span(links, &mut span);
            }
            spans.push(span);
        }
        for (col, &rj) in members.iter().enumerate() {
            let Some(row_j) = rows.get(rj).copied() else { continue };
            for tree in row_trees(&row_j).into_iter().flatten() {
                let (sources, k) = sources(&row_j.sides, tree, 1.0);
                let span = trees.binary_search(&tree).ok().and_then(|i| spans.get(i)).map_or(&[][..], Vec::as_slice);
                let Some(t) = self.trees.get_mut(tree) else { continue };
                t.respond(span, sources.get(..k).unwrap_or(&[]));
                for (r, &ri) in members.iter().enumerate() {
                    let Some(row_i) = rows.get(ri) else { continue };
                    let dv: f64 = row_i
                        .sides
                        .iter()
                        .map(|s| match *s {
                            Side::Body { tree: tt, link, j, .. } if tt == tree => {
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
        let free: Vec<f64> = members
            .iter()
            .enumerate()
            .map(|(k, &r)| kn_math::det::max(rows.get(r).map_or(0.0, |row| self.free_diagonal(row)), at(&a, n, k, k)))
            .collect();
        let reduced = kn_body::profile::phase("blk.factor", || Reduced::new(rows, &members, &a, &free));
        Block { rows: members, a, free, reduced }
    }

    /// A row's diagonal `J M⁻¹ Jᵀ` with each body it acts on taken as free, on its own rigid mass and inertia: what the
    /// row's diagonal would be if no joint of its trees held them. The trees' joints only add inertia to what a
    /// row moves (Rayleigh's theorem on constraints; Meirovitch, *Fundamentals of Vibrations*, 2001, section 7.14),
    /// so this is never below the row's diagonal in `A`. A row on a joint's coordinates (a limit, dry friction, a
    /// coupling) moves only the tree's own coordinates, and has its diagonal in `A` instead (0 here).
    fn free_diagonal(&self, row: &Row) -> f64 {
        row.sides
            .iter()
            .map(|s| match *s {
                Side::Body { tree, link, j, .. } => {
                    self.trees.get(tree).and_then(|t| t.links.get(link)).map_or(0.0, |l| {
                        let local = l.pose.rotation.inverse() * j.ang;
                        let turn = |x: f64, i: f64| if i > 0.0 { x * x / i } else { 0.0 };
                        let lin = if l.mass > 0.0 { j.lin.length_squared() / l.mass } else { 0.0 };
                        lin + turn(local.x, l.inertia.x) + turn(local.y, l.inertia.y) + turn(local.z, l.inertia.z)
                    })
                }
                Side::Dof { .. } | Side::Still => 0.0,
            })
            .sum()
    }

    /// A row's terms for this solve, from its kind, its velocity now and its impulse so far.
    fn terms(&mut self, row: &Row, h: f64) -> Terms {
        let v = self.row_velocity(row);
        let rigid = |r: f64, lo: f64, hi: f64| Terms { r, lo, hi, soft: 0.0 };
        match row.kind {
            // Rigid: its position is projected exactly after each substep instead (see `Scene::project`).
            Kind::Equality => rigid(v, f64::NEG_INFINITY, f64::INFINITY),
            // A hard stop: rigid, closing a gap at most to zero; an overlap is projected out (`Scene::project`).
            Kind::Limit => rigid(v + kn_math::det::max(row.c, 0.0) / h, 0.0, f64::INFINITY),
            Kind::Bounded { max } => rigid(v, -max, max),
            Kind::Normal { .. } | Kind::Friction { .. } => rigid(v, 0.0, 0.0),
            // A spring-damper, the same in both passes (`ropes.rs`, `Part::rope_target`).
            Kind::Rope { beta, gamma, .. } => {
                Terms { r: v + self.rope_target(row, beta) / h, lo: 0.0, hi: f64::INFINITY, soft: gamma }
            }
        }
    }

    /// Solves each block exactly and applies the change in its rows' impulses. With `touched` (each tree, whether
    /// a velocity on it changed since the last solve), a block on untouched trees keeps its answer; a block that
    /// changes its impulses touches its trees, so a later block on one of them (another branch of a tree it reaches
    /// across) is solved again from the velocities it left.
    pub(crate) fn solve_blocks(
        &mut self,
        rows: &mut [Row],
        blocks: &[Block],
        h: f64,
        mut touched: Option<&mut [bool]>,
    ) {
        for block in blocks {
            if let Some(touched) = touched.as_deref() {
                let stale = block.rows.iter().filter_map(|&i| rows.get(i)).any(|row| {
                    row_trees(row)
                        .into_iter()
                        .flatten()
                        .any(|t| self.trees.slot(t).and_then(|s| touched.get(s)).copied().unwrap_or(true))
                });
                if !stale {
                    continue;
                }
            }
            let n = block.rows.len();
            if kn_body::profile::ENABLED {
                kn_body::profile::count(
                    if touched.is_some() { "blocks: solved relaxing" } else { "blocks: solved biased" },
                    1,
                );
                kn_body::profile::count("blocks: solved rows", u64::try_from(n).unwrap_or(u64::MAX));
            }
            let terms: Vec<Terms> = kn_body::profile::phase("blk.terms", || {
                block
                    .rows
                    .iter()
                    .map(|&i| {
                        rows.get(i).map_or(Terms { r: 0.0, lo: 0.0, hi: 0.0, soft: 0.0 }, |row| self.terms(row, h))
                    })
                    .collect()
            });
            let previous: Vec<f64> = block.rows.iter().map(|&i| rows.get(i).map_or(0.0, |r| r.lambda)).collect();
            // With x the new impulses: w = r + A (x − previous) = (r − A previous) + M x, M = A regularised.
            let mut m = block.a.clone();
            let mut base = vec![0.0; n];
            for i in 0..n {
                let t = terms.get(i).copied();
                let diag = at(&block.a, n, i, i);
                if let Some(slot) = m.get_mut(i * n + i) {
                    *slot += diag.abs() * REGULARISE + t.map_or(0.0, |t| t.soft);
                }
                let ap: f64 = (0..n).map(|k| at(&block.a, n, i, k) * previous.get(k).copied().unwrap_or(0.0)).sum();
                if let Some(slot) = base.get_mut(i) {
                    *slot = t.map_or(0.0, |t| t.r) - ap;
                }
            }
            let ties = self.ties(rows, block, &previous);
            let x = kn_body::profile::phase("blk.dense", || {
                if let (true, Some(r)) = (ties.is_empty(), &block.reduced) {
                    r.solve(&block.a, &base, (&terms, &block.free), &previous)
                } else if ties.is_empty() {
                    active_set(&m, &base, (&terms, &block.free), &previous, n)
                } else {
                    let tied = tie::tied(&m, &base, (&terms, &block.free), &previous, n, &ties);
                    tie::record_slides(rows, block, (&m, &base), &tied, &ties);
                    tied.x
                }
            });
            for (k, &ri) in block.rows.iter().enumerate() {
                let new = x.get(k).copied().unwrap_or(0.0);
                let Some(row) = rows.get_mut(ri) else { continue };
                let delta = new - row.lambda;
                row.lambda = new;
                let copy = *row;
                if delta != 0.0 {
                    self.apply_row(&copy, delta);
                    if let Some(touched) = touched.as_deref_mut() {
                        for t in row_trees(&copy).into_iter().flatten() {
                            if let Some(slot) = self.trees.slot(t).and_then(|s| touched.get_mut(s)) {
                                *slot = true;
                            }
                        }
                    }
                }
            }
        }
    }
}

/// The profile's counts of a substep's blocks (`kn_body::profile`): how many, their rows, the largest, and the dense
/// work their sizes cost (`n³`).
fn count_blocks(blocks: &[Block], contacts: usize) {
    use kn_body::profile::count;
    count("blocks: built", u64::try_from(blocks.len()).unwrap_or(u64::MAX));
    count("blocks: contact rows", u64::try_from(contacts).unwrap_or(u64::MAX));
    for b in blocks {
        let n = u64::try_from(b.rows.len()).unwrap_or(u64::MAX);
        count("blocks: joint rows", n);
        count("blocks: n^3", n * n * n);
        count(&format!("blocks: size {:>3}..", if n < 8 { n } else { n / 8 * 8 }), 1);
    }
}

/// Finds impulses `x` within their bounds with `w = base + M x` zero on free rows and pushing outward at bounds
/// (`alone`: each row's diagonal with its bodies free, for finding dependent rows).
fn active_set(m: &[f64], base: &[f64], (terms, alone): (&[Terms], &[f64]), start: &[f64], n: usize) -> Vec<f64> {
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
        if kn_body::profile::ENABLED {
            kn_body::profile::count("blocks: active-set solves", 1);
        }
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
        let reference: Vec<f64> = free.iter().map(|&i| alone.get(i).copied().unwrap_or(0.0)).collect();
        if !solve_symmetric(&mut sub, &mut rhs, &reference, f) {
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
