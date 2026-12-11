//! Soft projected Gauss-Seidel over the rows (Catto, "Solver2D", 2024): each row is a stiff spring-damper of
//! frequency `f` and damping ratio `ζ` while biased, then relaxed rigidly without bias so the position correction
//! adds no energy.

use kn_body::profile::phase;
use kn_math::det::{clamp, max};

use super::block::Block;
use super::cluster::Clusters;
use super::rows::{CONTACT_DAMPING, CONTACT_HERTZ, Kind, NO_FAST, Owner, Row, Side};
use crate::Scene;
use kn_articulation::{Source, Tree};
use kn_body::Sv;

/// The largest speed at which overlap is pushed out, in m/s.
pub(crate) const MAX_PUSH: f64 = 3.0;

/// A soft constraint's coefficients for a substep `h` (Catto 2024, "soft step").
#[derive(Clone, Copy, Debug)]
pub(crate) struct Soft {
    pub(crate) bias_rate: f64,
    pub(crate) mass_scale: f64,
    pub(crate) impulse_scale: f64,
}

impl Soft {
    pub(crate) fn new(hertz: f64, zeta: f64, h: f64) -> Self {
        let omega = core::f64::consts::TAU * hertz;
        let a1 = 2.0 * zeta + h * omega;
        let a2 = h * omega * a1;
        let a3 = 1.0 / (1.0 + a2);
        Self { bias_rate: omega / a1, mass_scale: a2 * a3, impulse_scale: a3 }
    }

    pub(super) const RIGID: Self = Self { bias_rate: 0.0, mass_scale: 1.0, impulse_scale: 0.0 };
}

impl Scene<'_> {
    /// `J v` for a row, the trees' pending impulses included (`kn-articulation`, `sparse.rs`).
    pub(super) fn row_velocity(&mut self, row: &Row) -> f64 {
        let mut v = 0.0;
        for s in &row.sides {
            v += match *s {
                Side::Still => 0.0,
                Side::Body { tree, link, j } => self.trees.get_mut(tree).map_or(0.0, |t| t.velocity_at(link).0.dot(j)),
                Side::Dof { tree, link, j } => self.trees.get_mut(tree).map_or(0.0, |t| t.velocity_at(link).1.dot(j)),
            };
        }
        v
    }

    /// The distinct trees a row touches.
    pub(super) fn row_trees(row: &Row) -> [Option<usize>; 3] {
        let mut out = [None; 3];
        for (slot, s) in out.iter_mut().zip(&row.sides) {
            *slot = match *s {
                Side::Body { tree, .. } | Side::Dof { tree, .. } => Some(tree),
                Side::Still => None,
            };
        }
        if out[1] == out[0] {
            out[1] = None;
        }
        if out[2] == out[0] || out[2] == out[1] {
            out[2] = None;
        }
        out
    }

    /// Applies an impulse `lambda` along a row.
    pub(super) fn apply_row(&mut self, row: &Row, lambda: f64) {
        if row.fast[0].is_some() {
            for &(tree, response) in row.fast.iter().flatten() {
                if let Some(t) = self.trees.get_mut(tree) {
                    let d = response * lambda;
                    t.root_sv += d;
                    if let Some(l) = t.links.first_mut() {
                        l.v += d;
                    }
                }
            }
            return;
        }
        for tree in Self::row_trees(row).into_iter().flatten() {
            let (sources, n) = Self::sources(&row.sides, tree, lambda);
            if let (Some(t), Some(src)) = (self.trees.get_mut(tree), sources.get(..n)) {
                t.push_impulse(src);
            }
        }
    }

    /// Adds the impulses pushed on the general solver's trees to their velocities (`kn-articulation`, `sparse.rs`).
    pub(crate) fn flush_trees(&mut self) {
        for k in 0..self.lone.general_trees.len() {
            if let Some(t) = self.lone.general_trees.get(k).copied().and_then(|ti| self.trees.get_mut(ti)) {
                t.flush();
            }
        }
    }

    /// The row's effective mass, `1 / (J M⁻¹ Jᵀ)`, or 0 if nothing can move.
    /// Sets a row's effective mass and, when its moving sides are all lone bodies, their responses.
    pub(crate) fn prepare_row(&mut self, row: &mut Row) {
        let mut fast = NO_FAST;
        let mut all_lone = true;
        let mut slot = 0;
        for s in &row.sides {
            match *s {
                Side::Still => {}
                Side::Body { tree, j, .. } if self.trees.get(tree).is_some_and(Tree::is_lone) && slot < 2 => {
                    let distinct = fast.iter().flatten().all(|&(other, _)| other != tree);
                    let response = self.trees.get(tree).map_or(Sv::ZERO, |t| t.root_ia_inv.mul_motion(j));
                    if let (true, Some(f)) = (distinct, fast.get_mut(slot)) {
                        *f = Some((tree, response));
                        slot += 1;
                    } else {
                        all_lone = false;
                    }
                }
                _ => all_lone = false,
            }
        }
        if all_lone && slot > 0 {
            let k: f64 = row
                .sides
                .iter()
                .filter_map(|s| match *s {
                    Side::Body { tree, j, .. } => fast.iter().flatten().find(|f| f.0 == tree).map(|f| f.1.dot(j)),
                    _ => None,
                })
                .sum();
            row.mass = if k > 1e-12 { 1.0 / k } else { 0.0 };
            row.fast = fast;
        } else {
            row.fast = NO_FAST;
            // A contact row on a tree with no kept impulse waits for its mass until a pass needs it (`mass_of`): most
            // are speculative points across gaps that never close, and the mass costs a pass along each side's path.
            let contact = matches!(row.kind, Kind::Normal { .. } | Kind::Friction { .. });
            row.mass = if contact && row.lambda == 0.0 { f64::NAN } else { self.row_mass(row) };
        }
    }

    /// Row `i`'s effective mass, found now if it was left for later (`prepare_row`).
    fn mass_of(&mut self, rows: &mut [Row], i: usize) -> f64 {
        let Some(row) = rows.get(i).copied() else { return 0.0 };
        if !row.mass.is_nan() {
            return row.mass;
        }
        let mass = self.row_mass(&row);
        if let Some(r) = rows.get_mut(i) {
            r.mass = mass;
        }
        mass
    }

    pub(crate) fn row_mass(&mut self, row: &Row) -> f64 {
        let mut k = 0.0;
        for tree in Self::row_trees(row).into_iter().flatten() {
            let (sources, n) = Self::sources(&row.sides, tree, 1.0);
            let Some(t) = self.trees.get_mut(tree) else { continue };
            let src = sources.get(..n).unwrap_or(&[]);
            // The response along the row's own paths to the root: its links are all it reads.
            let mut span = core::mem::take(&mut t.path);
            t.span(
                src.iter().map(|s| match *s {
                    Source::Link(i, _) | Source::Joint(i, _) => i,
                }),
                &mut span,
            );
            t.respond(&span, src);
            t.path = span;
            for s in &row.sides {
                k += match *s {
                    Side::Body { tree: tt, link, j } if tt == tree => {
                        t.links.get(link).map_or(0.0, |l| l.dyn_.dv.dot(j))
                    }
                    Side::Dof { tree: tt, link, j } if tt == tree => {
                        t.links.get(link).map_or(0.0, |l| l.dyn_.dqd.dot(j))
                    }
                    _ => 0.0,
                };
            }
        }
        if k > 1e-12 { 1.0 / k } else { 0.0 }
    }

    /// Applies every row's kept impulse.
    /// A row held through the free motion (a loop joint's linear row, a contact's) skips the trees that held it (`held.rs`).
    pub(crate) fn warm_start(&mut self, rows: &[Row]) {
        for row in rows {
            if row.lambda == 0.0 {
                continue;
            }
            if row.held == 0.0 || !Self::row_trees(row).into_iter().flatten().any(|t| self.holds(t)) {
                self.apply_row(row, row.lambda);
                continue;
            }
            for tree in Self::row_trees(row).into_iter().flatten() {
                if self.applied_in_free_motion(row, tree) {
                    continue;
                }
                let (sources, n) = Self::sources(&row.sides, tree, row.lambda);
                if let (Some(t), Some(src)) = (self.trees.get_mut(tree), sources.get(..n)) {
                    t.push_impulse(src);
                }
            }
        }
    }

    /// One sweep over the rows, with position correction (`bias`) or without (relaxing): the contacts by
    /// projected Gauss-Seidel, then the joint rows exactly, block by block, so a gear train ends each sweep in
    /// mesh.
    pub(crate) fn sweep(&mut self, rows: &mut [Row], (blocks, clusters): (&[Block], &Clusters), bias: bool) {
        let h = self.substep();
        let contact = contact_soft(h);
        let first_contact = first_contact(rows);
        // In the relaxing sweep a block's answer from the biased one still holds unless a velocity it reads has
        // changed since: a contact row here, or the packed solver's relaxing pass on a body it shares.
        let mut touched = if bias { Vec::new() } else { vec![false; self.trees.len()] };
        for &i in &self.lone.shared {
            if let Some(slot) = self.lone.trees.get(i).and_then(|&t| touched.get_mut(t)) {
                *slot = true;
            }
        }
        for i in first_contact..rows.len() {
            let Some(row) = rows.get(i).copied() else { continue };
            if row.mass == 0.0 || clusters.member.get(i).copied().unwrap_or(false) {
                continue;
            }
            let idle = row.lambda == 0.0 && row.mass.is_nan();
            let new = match row.kind {
                Kind::Normal { .. } => {
                    let v = self.row_velocity(&row);
                    // The biased pass reads where the row was built, with its drift; the relaxing one reads the
                    // positions already moved.
                    let s = if bias { row.c } else { self.separation(&row.kind).0 };
                    let (b, soft) = speculative(s, h, bias, contact);
                    // A row with no impulse that its velocity does not close stays at none, whatever its mass.
                    if idle && v + b >= 0.0 {
                        continue;
                    }
                    let mass = self.mass_of(rows, i);
                    let d = -mass * soft.mass_scale * (v + b) - soft.impulse_scale * row.lambda;
                    max(row.lambda + d, 0.0)
                }
                Kind::Friction { normal, mu, .. } => {
                    let limit = rows.get(normal).map_or(0.0, |n| n.lambda) * mu;
                    // Friction with no impulse under a contact that does not push stays at none.
                    if idle && limit == 0.0 {
                        continue;
                    }
                    let v = self.row_velocity(&row);
                    let mass = self.mass_of(rows, i);
                    clamp(row.lambda - mass * v, -limit, limit)
                }
                Kind::Limit | Kind::Bounded { .. } | Kind::Equality => continue,
            };
            let delta = new - row.lambda;
            if delta != 0.0 {
                self.apply_row(&row, delta);
                for t in Self::row_trees(&row).into_iter().flatten() {
                    if let Some(slot) = touched.get_mut(t) {
                        *slot = true;
                    }
                }
            }
            if let Some(r) = rows.get_mut(i) {
                r.lambda = new;
            }
        }
        phase("sweep.clusters", || self.solve_clusters(rows, clusters, bias, &mut touched));
        phase("sweep.blocks", || self.solve_blocks(rows, blocks, h, (!bias).then_some(touched.as_slice())));
        self.flush_trees();
        if std::env::var_os("KN_CDBG").is_some() {
            let (mut n, mut f, mut cmin, mut held, mut active) = (0, 0.0, f64::INFINITY, 0.0, 0);
            for i in first_contact..rows.len() {
                let Some(row) = rows.get(i).copied() else { continue };
                if let Kind::Normal { .. } = row.kind {
                    n += 1;
                    f += row.lambda / h;
                    held += row.held / h;
                    if row.lambda > 0.0 { active += 1; }
                    let s = self.separation(&row.kind).0;
                    cmin = kn_math::det::min(cmin, s);
                }
            }
            eprintln!("    sweep bias {bias}: normals {n} active {active} force {f:.0} held {held:.0} min sep {cmin:.4}");
        }
    }

    /// Keeps each row's impulse for the next substep and step.
    pub(crate) fn store_impulses(&mut self, rows: &[Row]) {
        let h = self.substep();
        for row in rows {
            match row.owner {
                Owner::Contact { point, axis } => {
                    if let Some(p) = self.contacts.points_mut().get_mut(point) {
                        match axis {
                            0 => p.lambda_n = row.lambda,
                            k => {
                                if let Some(t) = p.lambda_t.get_mut(k - 1) {
                                    *t = row.lambda;
                                }
                            }
                        }
                    }
                }
                Owner::Loop { joint, row: r } => {
                    if let Some(j) = self.joints.get_mut(joint) {
                        if let Some(slot) = j.lambda.get_mut(r) {
                            *slot = row.lambda;
                        }
                        j.lambda_step = h;
                        // The least mass of the linear rows that can move: a row with nothing to move (the out-of-plane
                        // row of a planar linkage, mass 0) has no swing, and taken as the least it hid the loop's
                        // frequency from the substep count altogether.
                        let mass = if row.mass > 0.0 { row.mass } else { f64::INFINITY };
                        if r == 0 {
                            j.loop_mass = mass;
                        } else if r < 3 {
                            j.loop_mass = kn_math::det::min(j.loop_mass, mass);
                        }
                    }
                }
                Owner::Limit { joint, upper } => {
                    if let Some(slot) =
                        self.joints.get_mut(joint).and_then(|j| j.lambda.get_mut(if upper { 4 } else { 3 }))
                    {
                        *slot = row.lambda;
                    }
                }
                Owner::JointFriction { .. } => {}
                Owner::Coupling(c) => {
                    if let Some(c) = self.couplings.get_mut(c) {
                        c.lambda = row.lambda;
                    }
                }
            }
        }
    }
}

/// A one-sided row's bias and softness: a gap closes at most to zero this substep (speculative), an overlap is
/// pushed out softly while biased.
pub(crate) fn speculative(c: f64, h: f64, bias: bool, soft: Soft) -> (f64, Soft) {
    if c > 0.0 {
        (c / h, Soft::RIGID)
    } else if bias {
        (max(soft.bias_rate * c, -MAX_PUSH), soft)
    } else {
        (0.0, Soft::RIGID)
    }
}

/// The contacts' soft step for a substep `h`: their spring's frequency, at most a quarter of the substep's rate.
pub(crate) fn contact_soft(h: f64) -> Soft {
    Soft::new(kn_math::det::min(CONTACT_HERTZ, 0.25 / h), CONTACT_DAMPING, h)
}

/// The index of the first contact row: the joint rows come first.
pub(crate) fn first_contact(rows: &[Row]) -> usize {
    rows.iter().position(|r| matches!(r.kind, Kind::Normal { .. } | Kind::Friction { .. })).unwrap_or(rows.len())
}
