//! A tree's contacts against one body solved exactly, cluster by cluster: blocked Gauss-Seidel.
//!
//! A rope laid over a sheave touches it with a row of consecutive links, each pressed in by the rope's tension
//! (`T θ` in all over a wrap of `θ`). The links are joined, so an impulse on one link's contact moves its neighbours'
//! contacts nearly as much as its own: their matrix `J M⁻¹ Jᵀ` is that of a chain of springs, on which Gauss-Seidel
//! gains only a fraction `1 − cos²(π / (n + 1))` of the error each sweep (Saad, *Iterative Methods for Sparse Linear
//! Systems*, 2nd ed., chapter 4). With one sweep a substep, a 500 kg block on a rope over a 0.45 m bar took ten
//! substeps to build the 7.7 kN its wrap needs, the rope sank 3 mm into the bar meanwhile, the contacts' impulses
//! then collapsed and the rope cut through the bar (`kn-physics` test `a_rope_over_a_bar_holds_its_load`); the
//! stress gate's crane let its 4.6 t load through its boom's sheave that way.
//!
//! So the contacts between an articulated tree's links and one body (a sheave, a drum, the ground under a track)
//! are gathered into a cluster, and each cluster's rows, normals and friction together, are solved directly as the
//! joint rows' blocks are (`block.rs`): `A` from the tree's exact responses, an active set for which normals push
//! and which friction rows slip. Gauss-Seidel then runs between the clusters and the other rows instead of between
//! every pair of links: the blocked Gauss-Seidel of the contact literature (Erleben, "Numerical methods for linear
//! complementarity problems in physics-based animation", SIGGRAPH 2013 course notes, section 6; Jean, "The
//! non-smooth contact dynamics method", *Computer Methods in Applied Mechanics and Engineering* 177, 1999).
//!
//! A clustered normal is rigid: its overlap is still pushed out at the soft rate while biased, but without the soft
//! step's give. That give, `Δλ = −m s (v + b) − i λ` (Catto, "Solver2D", 2024), settles where
//! `v + b = −(i / s) λ / m`: a spring of stiffness `m ω²` with `m` the row's own effective mass, a link's kilogram or
//! two. Under a rope's tension each link's contact carried a kilonewton on 88 kN/m, so the 500 kg block's rope sank
//! into the bar by a centimetre a substep, the loop joints' old failure (issue #14). The relaxing pass then takes
//! the push-out speed back out, as it does every row's. Each friction row is bounded by `μ` times its normal's
//! impulse, re-solved once with the normals just found (box friction with the normal fixed for the solve, as
//! Gauss-Seidel bounds it).

use std::collections::BTreeMap;

use super::block::{Block, REGULARISE, Terms};
use super::dense::at;
use super::qp::{Bounds, box_qp};
use super::rows::{Kind, Row, Side};
use super::solve::{Soft, speculative};
use crate::Scene;

/// The most normals in one cluster: a longer wrap is split into consecutive runs of this many, so a block stays
/// a 48-row solve.
const MAX_NORMALS: usize = 16;

/// The substep's contact clusters, and which rows they hold (the sweep's Gauss-Seidel passes skips those).
#[derive(Clone, Debug, Default)]
pub(crate) struct Clusters {
    pub(crate) blocks: Vec<Block>,
    pub(crate) member: Vec<bool>,
}

impl Scene<'_> {
    /// Gathers the contacts on articulated trees into clusters, each the rows that push or overlap between a tree's
    /// links and the body most of them touch, with their friction rows.
    pub(crate) fn contact_clusters(&mut self, rows: &[Row]) -> Clusters {
        let first = super::solve::first_contact(rows);
        if std::env::var_os("KN_NOCL").is_some() {
            return Clusters { blocks: Vec::new(), member: vec![false; rows.len()] };
        }
        let mut eligible: Vec<(usize, usize, usize)> = Vec::new();
        for (i, row) in rows.iter().enumerate().skip(first) {
            let Kind::Normal { a, b, .. } = row.kind else { continue };
            // A gap still open with no impulse is left to Gauss-Seidel: most such rows never close.
            if row.fast[0].is_some() || (row.lambda <= 0.0 && row.c > 0.0) {
                continue;
            }
            let articulated = row.sides.iter().any(|s| {
                matches!(*s, Side::Body { tree, .. } if self.trees.get(tree).is_some_and(|t| t.links.len() > 1))
            });
            if articulated {
                eligible.push((i, a, b));
            }
        }
        // Each row joins the cluster of whichever of its bodies more rows touch: the sheave, not one of the links.
        let mut count: BTreeMap<usize, usize> = BTreeMap::new();
        for &(_, a, b) in &eligible {
            *count.entry(a).or_default() += 1;
            *count.entry(b).or_default() += 1;
        }
        let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for &(i, a, b) in &eligible {
            let (ca, cb) = (count.get(&a).copied().unwrap_or(0), count.get(&b).copied().unwrap_or(0));
            let key = if ca > cb || (ca == cb && a < b) { a } else { b };
            groups.entry(key).or_default().push(i);
        }
        let mut clusters = Clusters { blocks: Vec::new(), member: vec![false; rows.len()] };
        for normals in groups.into_values() {
            for run in normals.chunks(MAX_NORMALS).filter(|run| run.len() > 1) {
                let mut members = Vec::with_capacity(3 * run.len());
                for &i in run {
                    members.push(i);
                    // A normal's friction rows follow it.
                    for k in [i + 1, i + 2] {
                        if matches!(rows.get(k).map(|r| r.kind), Some(Kind::Friction { normal, .. }) if normal == i) {
                            members.push(k);
                        }
                    }
                }
                for &m in &members {
                    if let Some(slot) = clusters.member.get_mut(m) {
                        *slot = true;
                    }
                }
                clusters.blocks.push(self.block_matrix(rows, members));
            }
        }
        clusters
    }

    /// Solves each cluster exactly, biased (`bias`, softened by `contact`) or relaxing, and applies the change in
    /// its rows' impulses, marking the trees it moved in `touched`.
    pub(crate) fn solve_clusters(
        &mut self,
        rows: &mut [Row],
        clusters: &Clusters,
        (bias, contact): (bool, Soft),
        touched: &mut [bool],
    ) {
        let h = self.substep();
        for block in &clusters.blocks {
            let n = block.rows.len();
            let mut terms = Vec::with_capacity(n);
            let mut m = block.a.clone();
            for (k, &ri) in block.rows.iter().enumerate() {
                let Some(row) = rows.get(ri).copied() else {
                    terms.push(Terms { r: 0.0, lo: 0.0, hi: 0.0 });
                    continue;
                };
                let v = self.row_velocity(&row);
                let diag = at(&block.a, n, k, k);
                let extra = diag.abs() * REGULARISE;
                terms.push(match row.kind {
                    Kind::Normal { .. } => {
                        let s = if bias { row.c } else { self.separation(&row.kind).0 };
                        let (b, _) = speculative(s, h, bias, contact);
                        Terms { r: v + b, lo: 0.0, hi: f64::INFINITY }
                    }
                    Kind::Friction { normal, mu, .. } => {
                        let bound = if std::env::var_os("KN_NOFR").is_some() { 0.0 } else { mu * rows.get(normal).map_or(0.0, |r| r.lambda) };
                        Terms { r: v, lo: -bound, hi: bound }
                    }
                    Kind::Limit | Kind::Bounded { .. } | Kind::Equality => Terms { r: 0.0, lo: 0.0, hi: 0.0 },
                });
                if let Some(slot) = m.get_mut(k * n + k) {
                    *slot += extra;
                }
            }
            let previous: Vec<f64> = block.rows.iter().map(|&i| rows.get(i).map_or(0.0, |r| r.lambda)).collect();
            // w = r + A (x − previous) + γ x = (r − A previous) + M x.
            let base: Vec<f64> = (0..n)
                .map(|i| {
                    let ap: f64 = (0..n).map(|k| at(&block.a, n, i, k) * previous.get(k).copied().unwrap_or(0.0)).sum();
                    terms.get(i).map_or(0.0, |t| t.r) - ap
                })
                .collect();
            let bounds = |terms: &[Terms]| -> Vec<Bounds> { terms.iter().map(|t| Bounds { lo: t.lo, hi: t.hi }).collect() };
            let mut x = box_qp(&m, &base, &bounds(&terms), &previous, n);
            // The friction rows' bounds from the normals just found, and once more.
            if std::env::var_os("KN_NOFR").is_none() && rebound(rows, block, &x, &mut terms) {
                x = box_qp(&m, &base, &bounds(&terms), &x, n);
            }
            if std::env::var_os("KN_CLDBG").is_some() {
                for (k, &ri) in block.rows.iter().enumerate() {
                    let (Some(t), Some(row)) = (terms.get(k), rows.get(ri)) else { continue };
                    if let Kind::Normal { .. } = row.kind {
                        let w: f64 = base.get(k).copied().unwrap_or(0.0) + (0..n).map(|j| at(&m, n, k, j) * x.get(j).copied().unwrap_or(0.0)).sum::<f64>();
                        eprintln!("      bias {bias} row {ri} r {:.4} c {:.4} prev {:.3} x {:.3} w {:.2e} Akk {:.3e}", t.r, row.c, previous.get(k).copied().unwrap_or(0.0), x.get(k).copied().unwrap_or(0.0), w, at(&block.a, n, k, k));
                    }
                }
            }
            for (k, &ri) in block.rows.iter().enumerate() {
                let new = x.get(k).copied().unwrap_or(0.0);
                let Some(row) = rows.get_mut(ri) else { continue };
                let delta = new - row.lambda;
                row.lambda = new;
                let copy = *row;
                if delta != 0.0 {
                    self.apply_row(&copy, delta);
                    for t in Self::row_trees(&copy).into_iter().flatten() {
                        if let Some(slot) = touched.get_mut(t) {
                            *slot = true;
                        }
                    }
                }
            }
            if std::env::var_os("KN_CLDBG").is_some() {
                let after: Vec<String> = block.rows.iter().filter_map(|&ri| rows.get(ri).copied()).filter(|r| matches!(r.kind, Kind::Normal { .. })).map(|r| format!("{:.4}", self.row_velocity(&r))).collect();
                eprintln!("      after bias {bias}: v {after:?}");
            }
        }
    }
}

/// Sets each friction row's bounds to `μ` times its normal's impulse in `x` (when its normal is in the block);
/// returns whether any bound changed.
fn rebound(rows: &[Row], block: &Block, x: &[f64], terms: &mut [Terms]) -> bool {
    let mut changed = false;
    for (k, &ri) in block.rows.iter().enumerate() {
        let Some(Kind::Friction { normal, mu, .. }) = rows.get(ri).map(|r| r.kind) else { continue };
        let Some(pushed) = block.rows.iter().position(|&r| r == normal).and_then(|p| x.get(p).copied()) else {
            continue;
        };
        let bound = mu * pushed;
        if let Some(t) = terms.get_mut(k)
            && t.hi != bound
        {
            *t = Terms { r: t.r, lo: -bound, hi: bound };
            changed = true;
        }
    }
    changed
}
