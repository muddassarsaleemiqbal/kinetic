//! Soft projected Gauss-Seidel over the rows (Catto, "Solver2D", 2024): each row is a stiff spring-damper of
//! frequency `f` and damping ratio `ζ` while biased, then relaxed rigidly without bias so the position correction
//! adds no energy.

use kn_body::profile::phase;
use kn_math::det::{clamp, max};

use super::block::Block;
use super::rows::{CONTACT_DAMPING, CONTACT_HERTZ, Kind, NO_FAST, Owner, Row, Side, row_trees, sources};
use crate::Scene;
use crate::part::Part;
use crate::view::View;
use kn_articulation::{Source, Tree};
use kn_body::Sv;

mod chain;
mod cluster;
mod disk;
pub(crate) use chain::Chain;
use cluster::Cluster;
pub(crate) use disk::disk_block;

/// The largest speed at which overlap is pushed out, in m/s.
pub(crate) const MAX_PUSH: f64 = 3.0;

/// A row whose response `J M⁻¹ Jᵀ` is below this fraction of its sides' responses as free bodies moves nothing: what
/// is left is rounding in a direction its joints block. Ω's product is rounding linear in `ε` there (the round 11b
/// review, finding 3), of order `ε` times the free response, measured at 1e-16 of it (a 1.25 mg foam lever: 8e-11
/// against 8e5; a 10 g steel one: 1e-14 against 100): an absolute cutoff of 1e-12 let the foam lever's thrust face
/// push with a mass of up to 1e12 along its hinge's axis and spin it at 7 rad/s. A real row can be far below its
/// lightest side's free response, though: a 1 g part on a slider on a 50 t turntable meets a stop across its slider
/// with `r² / I`, 4e-13 of the part's own, and at 1e-12 the turntable swept the part through the stop (the round 12
/// review, risk 8). So a hundred times rounding: 1e-14.
pub(super) const BLOCKED: f64 = 1e-14;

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

impl Part<'_> {
    /// `J v` for a row, the trees' pending impulses included (`kn-articulation`, `sparse.rs`).
    pub(super) fn row_velocity(&mut self, row: &Row) -> f64 {
        let mut v = 0.0;
        for s in &row.sides {
            v += match *s {
                Side::Still => 0.0,
                Side::Body { tree, link, j, .. } => {
                    self.trees.get_mut(tree).map_or(0.0, |t| t.velocity_at(link).0.dot(j))
                }
                Side::Dof { tree, link, j } => self.trees.get_mut(tree).map_or(0.0, |t| t.velocity_at(link).1.dot(j)),
            };
        }
        v
    }

    /// Applies an impulse `lambda` along a row.
    pub(super) fn apply_row(&mut self, row: &Row, lambda: f64) {
        if matches!(row.fast, [Some(_), _]) {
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
        for tree in row_trees(row).into_iter().flatten() {
            let (sources, n) = sources(&row.sides, tree, lambda);
            if let (Some(t), Some(src)) = (self.trees.get_mut(tree), sources.get(..n)) {
                t.push_impulse(src);
            }
        }
    }

    /// Adds the impulses pushed on the general solver's trees to their velocities (`kn-articulation`, `sparse.rs`).
    pub(crate) fn flush_trees(&mut self) {
        let general = self.general_trees;
        for (ti, t) in self.trees.mine_mut() {
            if general.binary_search(&ti).is_ok() {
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
            // A joint row has none: its block's matrix holds its response (`block.rs`), and nothing reads its own (scene
            // A's 280 joint rows paid 0.03 ms a step for it).
            let contact = matches!(row.kind, Kind::Normal { .. } | Kind::Friction { .. });
            row.mass = if !contact {
                0.0
            } else if row.lambda == 0.0 {
                f64::NAN
            } else {
                self.row_mass(row)
            };
        }
        // A friction direction nothing can move along takes no impulse: the sweeps skip a row of no mass, and one
        // kept from a step when it could move stayed at any normal force, even none, and was read as a load on the
        // joints that block it (round 13 review, finding 8).
        if row.mass == 0.0 && matches!(row.kind, Kind::Friction { .. }) {
            row.lambda = 0.0;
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

    /// The one link a row moves, if every side of it that moves is a body side on that link of a tree the general
    /// solver steps (not a lone body, whose response is its inverse inertia already), and the row's summed direction
    /// there.
    fn single_link(&self, row: &Row) -> Option<(usize, usize, Sv)> {
        let mut found: Option<(usize, usize, Sv)> = None;
        for s in &row.sides {
            match *s {
                Side::Still => {}
                Side::Body { tree, link, j, .. } => match found {
                    None => found = Some((tree, link, j)),
                    Some((t, l, sum)) if t == tree && l == link => found = Some((t, l, sum + j)),
                    Some(_) => return None,
                },
                Side::Dof { .. } => return None,
            }
        }
        found.filter(|&(tree, ..)| self.trees.get(tree).is_some_and(|t| !t.is_lone()))
    }

    pub(crate) fn row_mass(&mut self, row: &Row) -> f64 {
        // A row on one link alone: `1 / (Jᵀ Ω J)` from the link's operational-space inverse inertia (`kn-articulation`,
        // `omega.rs`), the same as the response along its path to the root, to rounding.
        if let Some((tree, link, j)) = self.single_link(row) {
            let (k, free) =
                self.trees.get(tree).map_or((0.0, 0.0), |t| (j.dot(t.omega_mul(link, j)), t.free_response(link, j)));
            return if k > 0.0 && k > BLOCKED * free { 1.0 / k } else { 0.0 };
        }
        let free = self.free_scale(row);
        let mut k = 0.0;
        for tree in row_trees(row).into_iter().flatten() {
            let (sources, n) = sources(&row.sides, tree, 1.0);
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
                    Side::Body { tree: tt, link, j, .. } if tt == tree => {
                        t.links.get(link).map_or(0.0, |l| l.dyn_.dv.dot(j))
                    }
                    Side::Dof { tree: tt, link, j } if tt == tree => {
                        t.links.get(link).map_or(0.0, |l| l.dyn_.dqd.dot(j))
                    }
                    _ => 0.0,
                };
            }
        }
        let floor = free.map_or(1e-12, |f| BLOCKED * f);
        if k > 0.0 && k > floor { 1.0 / k } else { 0.0 }
    }

    /// The sum of a row's body sides' responses as free bodies ([`Tree::free_response`]), or `None` if a side is a
    /// joint's own degree of freedom, whose rows keep an absolute cutoff.
    fn free_scale(&self, row: &Row) -> Option<f64> {
        let mut free = 0.0;
        for s in &row.sides {
            match *s {
                Side::Still => {}
                Side::Body { tree, link, j, .. } => {
                    free += self.trees.get(tree).map_or(0.0, |t| t.free_response(link, j))
                }
                Side::Dof { .. } => return None,
            }
        }
        Some(free)
    }

    /// Applies every row's kept impulse.
    /// A row held through the free motion (a loop joint's linear row, a contact's) skips the trees that held it (`held.rs`).
    /// Each tree's impulses go up it in one push, not one a row: there is no read between them, so by linearity the
    /// pending sums are the same, to rounding (spike `train`).
    pub(crate) fn warm_start(&mut self, rows: &[Row]) {
        let mut all: Vec<(usize, Source)> = Vec::new();
        for row in rows {
            if row.lambda == 0.0 {
                continue;
            }
            let holds = row.held != 0.0 && row_trees(row).into_iter().flatten().any(|t| self.holds(t));
            if matches!(row.fast, [Some(_), _]) && !holds {
                self.apply_row(row, row.lambda);
                continue;
            }
            for tree in row_trees(row).into_iter().flatten() {
                let lambda =
                    if holds && self.applied_in_free_motion(row, tree) { row.lambda - row.held } else { row.lambda };
                if lambda == 0.0 {
                    continue;
                }
                let (sources, n) = sources(&row.sides, tree, lambda);
                all.extend(sources.iter().take(n).map(|&s| (tree, s)));
            }
        }
        all.sort_by_key(|&(tree, _)| tree);
        let mut batch: Vec<Source> = Vec::new();
        for same in all.chunk_by(|a, b| a.0 == b.0) {
            batch.clear();
            batch.extend(same.iter().map(|&(_, s)| s));
            if let Some(t) = same.first().and_then(|&(t, _)| self.trees.get_mut(t)) {
                t.push_impulse(&batch);
            }
        }
    }

    /// One sweep over the rows, with position correction (`bias`) or without (relaxing): the contacts by
    /// projected Gauss-Seidel, then the joint rows exactly, block by block, so a gear train ends each sweep in
    /// mesh.
    pub(crate) fn sweep(&mut self, rows: &mut [Row], blocks: &[Block], bias: bool) {
        let h = self.substep();
        let contact_hertz = kn_math::det::min(CONTACT_HERTZ, 0.25 / h);
        let contact = Soft::new(contact_hertz, CONTACT_DAMPING, h);
        let first_contact = first_contact(rows);
        // In the relaxing sweep a block's answer from the biased one still holds unless a velocity it reads has
        // changed since: a contact row here, or the packed solver's relaxing pass on a body it shares.
        // Each of the part's trees, by its slot.
        let mut touched = if bias { Vec::new() } else { vec![false; self.trees.len()] };
        for &t in self.shared_trees {
            if let Some(slot) = self.trees.slot(t).and_then(|s| touched.get_mut(s)) {
                *slot = true;
            }
        }
        // A run of consecutive rows each on one link, the links a handle and its children (a wagon's chassis and its
        // wheels: a normal and two friction rows a point), is solved against the cluster's exact local response: one
        // read at the handle, each row's velocity and impulse local, and the members' impulses pushed up the tree
        // once when it ends (`solve/cluster.rs`); a cluster's read and push go along the chain of handles from the
        // last one where the next is its child or its parent (`solve/chain.rs`), so a sweep along a train of wagons
        // pays a step a wagon, not a walk to the root and back. The rows' order is unchanged and the velocities are
        // the same, to rounding: a push and a read along the path to the root each row cost the solve nine tenths of
        // a 100,000-part vehicle's physics (decisions §26); the clusters and the chain took the train's physics from
        // 3.26 to 1.22 ms a step (spike `train`, decisions §34).
        let mut cl: Option<Cluster> = None;
        // A point's second friction row's impulse, decided with its first (`Part::disk`).
        let mut second: Option<f64> = None;
        for i in first_contact..rows.len() {
            let Some(row) = rows.get(i).copied() else { continue };
            let paired = second.take();
            if row.mass == 0.0 && paired.is_none() {
                continue;
            }
            let slow = matches!(row.fast, [None, _]);
            let single = if slow { self.single_link(&row) } else { None };
            let mut slot = self.join_cluster(&mut cl, single, slow);
            // The row's link's velocity, local to its cluster.
            let local: Option<Sv> = slot.and_then(|k| cl.as_ref().map(|c| self.cluster_velocity(c, k)));
            let read = |part: &mut Self, row: &Row| match (single, local) {
                (Some((_, _, j)), Some(v)) => j.dot(v),
                _ => part.row_velocity(row),
            };
            let idle = row.lambda == 0.0 && row.mass.is_nan();
            let new = match row.kind {
                Kind::Normal { .. } => {
                    let v = read(self, &row);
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
                    // Sticking, the biased pass also takes the anchors back to where they were: a row on a tree
                    // integrated to its free motion's end is built there, so its `c` is how far the anchors have
                    // moved apart along it since they were found, the free motion's drift beyond `h J v` included
                    // (`drift.rs`), and `c + h J v = 0` holds them, as the packed solver's friction cancels its drift
                    // (`lone/solve.rs`). Read from the velocity alone, with contacts no longer held through the free
                    // motion (`held.rs`), a welded box on a 20° slope crept by its drift, 3.4 mm in 10 s. A row on
                    // the other trees is put back by the projection (`project.rs`).
                    // A round side's `c` is its slip over the free motion, integrated (`rows.rs`, `round_slip`): its
                    // anchors, its centre of curvature plus its radius, travel with a rolling hub, and its material
                    // point turns away from the contact, so neither is where the slip has carried it, and either
                    // braked a rolling wheel at its friction limit (the round 11b review, finding 1).
                    let anchored = bias && row_trees(&row).into_iter().flatten().any(|t| self.holds(t));
                    let bias_of = |r: &Row| if anchored { r.c / h } else { 0.0 };
                    if let Some(new) = paired {
                        new
                    } else {
                        let v = read(self, &row) + bias_of(&row);
                        let mass = self.mass_of(rows, i);
                        // The point's other friction row, if it follows: both together, onto the disk.
                        let next = rows.get(i + 1).copied().filter(|n| {
                            matches!(n.kind, Kind::Friction { normal: m, .. } if m == normal) && n.mass != 0.0
                        });
                        match next {
                            Some(n) => {
                                let v2 = match (self.single_link(&n), single, local) {
                                    (Some((tn, ln, j)), Some((t, l, _)), Some(v)) if (tn, ln) == (t, l) => j.dot(v),
                                    _ if local.is_some() => {
                                        // The point's rows on two links (not met): read the general way.
                                        self.end_cluster(&mut cl);
                                        self.chain_commit();
                                        slot = None;
                                        self.row_velocity(&n)
                                    }
                                    _ => self.row_velocity(&n),
                                } + bias_of(&n);
                                let m2 = self.mass_of(rows, i + 1);
                                let inverse = |m: f64| if m > 0.0 { 1.0 / m } else { 0.0 };
                                let (k11, k22) = (inverse(mass), inverse(m2));
                                let k12 = if k11 > 0.0 && k22 > 0.0 { self.cross_response(&row, &n) } else { 0.0 };
                                let (a, b) = disk::disk_block([row.lambda, n.lambda], [v, v2], [k11, k12, k22], limit);
                                second = Some(b);
                                a
                            }
                            None => clamp(row.lambda - mass * v, -limit, limit),
                        }
                    }
                }
                Kind::Limit | Kind::Bounded { .. } | Kind::Equality | Kind::Rope { .. } => continue,
            };
            let delta = new - row.lambda;
            match (slot, cl.as_mut(), single) {
                (Some(k), Some(c), Some((_, _, j))) => {
                    if delta != 0.0 {
                        self.cluster_apply(c, k, j * delta);
                        self.touch(&row, &mut touched);
                    }
                }
                _ => self.push(&row, delta, &mut touched),
            }
            if let Some(r) = rows.get_mut(i) {
                r.lambda = new;
            }
        }
        self.end_cluster(&mut cl);
        self.chain_commit();
        phase("sweep.blocks", || self.solve_blocks(rows, blocks, h, (!bias).then_some(touched.as_mut_slice())));
        self.flush_trees();
    }
}

impl Part<'_> {
    /// Applies an impulse `delta` along a row up its trees, and marks them touched.
    fn push(&mut self, row: &Row, delta: f64, touched: &mut [bool]) {
        if delta == 0.0 {
            return;
        }
        self.apply_row(row, delta);
        self.touch(row, touched);
    }

    /// Marks a row's trees touched.
    fn touch(&self, row: &Row, touched: &mut [bool]) {
        for t in row_trees(row).into_iter().flatten() {
            if let Some(slot) = self.trees.slot(t).and_then(|s| touched.get_mut(s)) {
                *slot = true;
            }
        }
    }
}

impl Scene<'_> {
    /// Keeps each row's impulse for the next substep and step.
    pub(crate) fn store_impulses(&mut self, rows: &[Vec<Row>]) {
        let h = View::substep(self);
        for island in rows {
            // Stops kept with a loop joint's rows are held only as far as they persisted (`held.rs`).
            let looped = island.iter().any(|r| matches!(r.owner, Owner::Loop { .. }));
            for row in island {
                self.store_impulse(row, h, looped);
            }
        }
    }

    /// Keeps one row's impulse (`store_impulses`), its island `looped` if it has a loop joint's rows.
    fn store_impulse(&mut self, row: &Row, h: f64, looped: bool) {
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
                    // A linear row's force before, for what persisted (`held.rs`), at its own substep.
                    let step = j.lambda_step;
                    if let (Some(before), Some(&last)) = (j.before.get_mut(r), j.lambda.get(r)) {
                        *before = if step > 0.0 { last / step } else { 0.0 };
                    }
                    if let Some(slot) = j.lambda.get_mut(r) {
                        *slot = row.lambda;
                    }
                    // Set by the last linear row, after the three have read the step before (`loop_rows` builds
                    // them in order).
                    if r == 2 {
                        j.lambda_step = h;
                    }
                }
            }
            Owner::Limit { joint, upper } => {
                if let Some(j) = self.joints.get_mut(joint) {
                    let at = if upper { 4 } else { 3 };
                    // The force before, at this substep's length (`World::rescale_impulses`).
                    if let (Some(before), Some(&last)) = (j.before.get_mut(at), j.lambda.get(at)) {
                        *before = if h > 0.0 { last / h } else { 0.0 };
                    }
                    if let Some(slot) = j.lambda.get_mut(at) {
                        *slot = row.lambda;
                    }
                    j.persist = looped;
                }
            }
            Owner::JointFriction { .. } => {}
            Owner::Rope { rope, segment } => {
                if let Some(s) = self.ropes.get_mut(rope).and_then(|r| r.segments.get_mut(segment)) {
                    s.lambda = row.lambda;
                    s.lambda_step = h;
                    s.slide = match row.kind {
                        Kind::Rope { slide, .. } => slide,
                        _ => 0.0,
                    };
                }
            }
            Owner::Coupling(c) => {
                if let Some(c) = self.couplings.get_mut(c) {
                    c.lambda = row.lambda;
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

/// The index of the first contact row: the joint rows come first.
pub(crate) fn first_contact(rows: &[Row]) -> usize {
    rows.iter().position(|r| matches!(r.kind, Kind::Normal { .. } | Kind::Friction { .. })).unwrap_or(rows.len())
}
