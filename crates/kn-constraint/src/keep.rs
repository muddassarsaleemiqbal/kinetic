//! What a substep's rows leave behind: each one's impulse, kept for the next substep and step, and the last substep's on the
//! links and joints they acted on, for the readouts.
//!
//! The rows are read side by side, an island's together: a hundred people's 6,000 rows are three megabytes, and one thread that
//! went through them all three times at a substep's end took longer over it than four did over a pass of the solver (decisions
//! §1373). What the world keeps of them, a few numbers each, is put down after, in their order.

use kn_articulation::{ExternalEntry, ExternalKind};
use kn_body::Sv;
use kn_contact::ContactPoint;

use crate::Scene;
use crate::external::{external_rate, is_stiff};
use crate::held::persisted;
use crate::home::{at_home, islands_a_task, runs, split};
use crate::part::{Islands, Part};
use crate::rows::{Kind, Owner, Row, Side};
use crate::springs::{Spring, Sprung};
use crate::view::View;
use kn_articulation::JointPlace;

/// What is kept of an island's rows, and whether it has a loop joint's: stops, couplings and external rows kept with those are held
/// only as far as they persisted (`held.rs`).
#[derive(Debug, Default)]
pub(crate) struct Kept {
    looped: bool,
    /// Whether one of its external rows goes by a Coulomb law on another.
    coulomb: bool,
    /// Its springs' solved within their trees and then its external rows', each by its entry.
    externals: Placed<KeptExternal>,
    /// Its contact rows' impulses, each by its point: which of the point's rows, and the impulse.
    contacts: Placed<(usize, f64)>,
    /// Its other rows, by their places, but for those that leave what was there.
    others: Vec<usize>,
}

/// What is to be put down at some places of a list, and the first and the last of those.
#[derive(Debug)]
struct Placed<K> {
    all: Vec<(usize, K)>,
    span: (usize, usize),
}

impl<K> Default for Placed<K> {
    fn default() -> Self {
        Self { all: Vec::new(), span: (usize::MAX, 0) }
    }
}

impl<K> Placed<K> {
    fn push(&mut self, at: usize, k: K) {
        self.all.push((at, k));
        self.span = (self.span.0.min(at), self.span.1.max(at));
    }
}

/// Rows whose keepings are worth sharing out.
const ROWS: usize = 1_000;

/// What is kept of an external row ([`Scene::store_external`]).
#[derive(Clone, Copy, Debug)]
struct KeptExternal {
    lambda: f64,
    let_go: f64,
    rate: f64,
    stiff: bool,
    /// How far it has moved, where that was not put down already.
    moved: Option<f64>,
}

/// What is kept of an island's rows and of its springs solved within their trees over a substep `h`, the external rows `moved`
/// so far as it says, row by row.
pub(crate) fn kept_of(view: &impl View, (island, sprung): (&[Row], &[Sprung]), moved: &[Option<f64>], h: f64) -> Kept {
    let looped = island.iter().any(|r| matches!(r.owner, Owner::Loop { .. } | Owner::Loose { .. }));
    let coulomb = island.iter().any(|r| matches!(r.kind, Kind::External { coulomb: Some(_), .. }));
    let spring = |(tree, s): (usize, &Spring)| {
        let was = view.externals().get(s.entry()).map_or(0.0, |e| before(e, h));
        let let_go = if looped { 1.0 - persisted(s.lambda * was, s.lambda * s.lambda) } else { 0.0 };
        let rate = view.tree(tree).map_or(0.0, |t| s.rate(t));
        (s.entry(), KeptExternal { lambda: s.lambda, let_go, rate, stiff: false, moved: Some(s.went()) })
    };
    let mut kept = Kept { looped, coulomb, ..Kept::default() };
    kept.externals.all.reserve(sprung.iter().map(|s| s.springs.len()).sum());
    kept.contacts.all.reserve(island.len());
    for (ei, e) in sprung.iter().flat_map(|s| s.springs.iter().map(|spring| (s.tree, spring))).map(spring) {
        kept.externals.push(ei, e);
    }
    for (k, row) in island.iter().enumerate() {
        match row.owner {
            Owner::Contact { point, axis } => kept.contacts.push(point, (axis, row.lambda)),
            Owner::External(ei) => {
                if let Some(e) = kept_external(view, ei, row, h, looped) {
                    kept.externals.push(ei, KeptExternal { moved: moved.get(k).copied().flatten(), ..e });
                }
            }
            _ if is_idle(view, row, looped) => {}
            _ => kept.others.push(k),
        }
    }
    kept
}

/// Whether a joint stop's row pushes nothing and pushed nothing before, so that all that is kept of it stands
/// ([`Scene::store_impulse`]): nearly every stop there is.
fn is_idle(view: &impl View, row: &Row, looped: bool) -> bool {
    let Owner::Limit { joint, upper } = row.owner else { return false };
    let at = if upper { 4 } else { 3 };
    let nought = |of: &[f64; 6]| of.get(at) == Some(&0.0);
    row.lambda == 0.0
        && view.joints().get(joint).is_some_and(|j| nought(&j.lambda) && nought(&j.before) && j.persist == looped)
}

/// The impulse external entry `e` kept, over a substep `h`.
fn before(e: &ExternalEntry, h: f64) -> f64 {
    if e.lambda_step > 0.0 { e.lambda * h / e.lambda_step } else { 0.0 }
}

/// What is kept of external row `row`, entry `ei`'s: its impulse, and its rate, `J v` at the velocities kept.
fn kept_external(view: &impl View, ei: usize, row: &Row, h: f64, looped: bool) -> Option<KeptExternal> {
    let e = view.externals().get(ei)?;
    let was = before(e, h);
    Some(KeptExternal {
        lambda: row.lambda,
        let_go: if looped { 1.0 - persisted(row.lambda * was, row.lambda * row.lambda) } else { 0.0 },
        rate: external_rate(view, row, None),
        stiff: is_stiff(&row.kind, h),
        moved: None,
    })
}

impl Scene<'_> {
    /// Keeps each row's impulse for the next substep and step.
    pub(crate) fn store_impulses(&mut self, islands: &Islands) {
        let h = View::substep(self);
        let (scene, rows) = (&*self, &islands.rows);
        let one = |(island, sprung): (&Vec<Row>, &Vec<Sprung>)| kept_of(scene, (island, sprung), &[], h);
        let pieces = rows.iter().zip(&islands.sprung);
        let kept: Vec<Kept> = if islands_a_task(rows) > 1 { pieces.map(one).collect() } else { at_home(pieces, one) };
        self.put_down(rows, kept, h);
    }

    /// Puts down what was `kept` of each island's `rows`, in their order: what a contact point or an external row takes, side by side,
    /// each thread a share of the points and of the rows, whose places in memory are what it waits for. A row under a Coulomb law
    /// reads what another keeps, and takes its turn.
    pub(crate) fn put_down(&mut self, rows: &[Vec<Row>], kept: Vec<Kept>, h: f64) {
        let turns = kept.iter().any(|k| k.coulomb);
        if turns {
            for (ei, e) in kept.iter().flat_map(|k| &k.externals.all) {
                self.store_external(*ei, e, h);
            }
        } else {
            share_out(self.externals, &kept, |k| &k.externals, |e, kept| put_external(e, kept, h, None));
        }
        let points = self.contacts.points_mut();
        share_out(points, &kept, |k| &k.contacts, |p, &(axis, lambda)| store_contact(p, axis, lambda));
        for (island, kept) in rows.iter().zip(kept) {
            for row in kept.others.iter().filter_map(|&k| island.get(k)) {
                self.store_impulse(row, h, kept.looped);
            }
        }
    }

    /// Keeps one row's impulse (`store_impulses`), its island `looped` if it has a loop joint's rows.
    fn store_impulse(&mut self, row: &Row, h: f64, looped: bool) {
        match row.owner {
            Owner::Contact { .. } => {}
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
            Owner::Loose { joint, row: r } => self.store_loose(joint, r, row, h),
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
            // A tree joint's is not kept: its slots are its stops'.
            Owner::JointFriction { joint, dof } => {
                if let (Kind::Bounded { max, .. }, Some(slot)) =
                    (row.kind, self.joints.get_mut(joint).and_then(|j| j.slid.get_mut(dof)))
                {
                    *slot = row.lambda.abs() >= max * (1.0 - 1e-9);
                }
                if let Some(j) = self.joints.get_mut(joint).filter(|j| j.place == JointPlace::Loop)
                    && let at = crate::turning::slot(j.desc.kind, dof)
                    && let (Some(slot), Some(before)) = (j.lambda.get_mut(at), j.before.get_mut(at))
                {
                    *before = if h > 0.0 { *slot / h } else { 0.0 };
                    *slot = row.lambda;
                }
            }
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
                    match (row.kind, c.compliant.as_deref_mut()) {
                        (Kind::Compliant { row: t, .. }, Some(compliant)) => {
                            if let Some(slot) = compliant.lambda.get_mut(t) {
                                *slot = row.lambda;
                            }
                        }
                        _ => {
                            let kept = persisted(row.lambda * c.lambda, row.lambda * row.lambda);
                            c.let_go = if looped { 1.0 - kept } else { 0.0 };
                            c.lambda = row.lambda;
                        }
                    }
                }
            }
            // Kept apart ([`kept_external`]).
            Owner::External(_) => {}
        }
    }

    /// Keeps an external row's impulse, its force and its rate (`store_impulses`).
    fn store_external(&mut self, ei: usize, kept: &KeptExternal, h: f64) {
        // A Coulomb row's cap is its normal's push (`block/coulomb.rs`), as its normal's impulse stands kept.
        let coulomb = self.externals.get(ei).and_then(|e| e.coulomb).map(|c| {
            let push = self
                .externals
                .get(c.normal)
                .map_or(0.0, |n| if n.lambda_step > 0.0 { n.lambda * h / n.lambda_step } else { 0.0 });
            h * c.cohesion + c.mu * kn_math::det::max(push, 0.0)
        });
        if let Some(e) = self.externals.get_mut(ei) {
            put_external(e, kept, h, coulomb);
        }
    }
}

/// Keeps an external row's impulse, its force and its rate, its cap by a `coulomb` law if it has one.
fn put_external(e: &mut ExternalEntry, kept: &KeptExternal, h: f64, coulomb: Option<f64>) {
    let lambda = kept.lambda;
    (e.let_go, e.stiff, e.rate) = (kept.let_go, kept.stiff, kept.rate);
    e.moved = kept.moved.unwrap_or(e.moved);
    e.lambda = lambda;
    e.lambda_step = h;
    e.load = if h > 0.0 { lambda / h } else { 0.0 };
    // At its cap, to the rounding of the impulses: the cap it was solved with, before the next substep's kind
    // may move it (a cutter's bank deepening as it cuts).
    let most = match e.kind {
        ExternalKind::Bounded { slope: 0.0, .. } if coulomb.is_some() => coulomb.unwrap_or(0.0),
        ExternalKind::Bounded { cap, slope: 0.0, .. } => h * cap,
        ExternalKind::Resist { cap, .. } => h * cap,
        _ => 0.0,
    };
    e.saturated = most > 0.0 && lambda.abs() >= most * (1.0 - 1e-9);
}

/// Keeps the impulse `lambda` of a contact point's normal (`axis` 0) or of its friction.
fn store_contact(p: &mut ContactPoint, axis: usize, lambda: f64) {
    if axis == 0 {
        let kept = persisted(lambda * p.lambda_n, lambda * lambda);
        p.blow = if lambda == 0.0 { 0.0 } else { 1.0 - kept };
        (p.lambda_n, p.mean) = (lambda, kn_contact::Mean::NONE);
    } else if let Some(t) = p.lambda_t.get_mut(axis - 1) {
        *t = lambda;
    }
}

/// Puts what is `kept` for each of `items` by its place there, as `of` lists it, in that order, each thread a share of the items.
fn share_out<'k, T: Send, K: Sync + 'k>(
    items: &mut [T],
    kept: &'k [Kept],
    of: impl Fn(&'k Kept) -> &'k Placed<K> + Sync,
    put: impl Fn(&mut T, &K) + Sync,
) {
    let count: usize = kept.iter().map(|k| of(k).all.len()).sum();
    if count == 0 {
        return;
    }
    let runs = runs(items.len(), if count > ROWS { 1 } else { items.len() }, &[]);
    at_home(runs.iter().zip(split(items, &runs)), |(run, items)| {
        for (at, kept) in
            kept.iter().map(&of).filter(|k| k.span.0 < run.end && k.span.1 >= run.start).flat_map(|k| &k.all)
        {
            if let Some(item) = at.checked_sub(run.start).and_then(|at| items.get_mut(at)) {
                put(item, kept);
            }
        }
    });
}

impl Part<'_> {
    /// Adds the last substep's row impulses to the links and joints they acted on. A force held through the
    /// free motion (a loop joint's, a contact's) is already in its links' bias forces (`held.rs`), so only the rest
    /// is added there.
    pub(crate) fn record_impulses(&mut self, rows: &[Row]) {
        self.record_springs();
        for row in rows {
            for s in &row.sides {
                match *s {
                    Side::Body { tree, link, j, body } => {
                        let held = self.applied_in_free_motion(row, tree);
                        let lambda = if held { row.lambda - row.held } else { row.lambda };
                        let rider = self.bodies.get(body).and_then(|b| b.rider).map(|r| r.index);
                        // What was held through the free motion, as the link's bias force took it.
                        let held_part =
                            if held && rider.is_some() { self.held_on(row, body, j, tree, link) } else { j };
                        if let Some(l) = self.trees.get_mut(tree).and_then(|t| t.links.get_mut(link)) {
                            l.dyn_.impulse += j * lambda;
                            // A rider's share, whole: its weld's readout counts what was held through the free
                            // motion here too (`kn-articulation`, `composite.rs`).
                            if let Some(r) = rider.and_then(|i| l.riders.get_mut(i)) {
                                r.impulse += j * lambda + held_part * if held { row.held } else { 0.0 };
                            }
                        }
                    }
                    Side::Dof { tree, link, j } => {
                        let lambda =
                            if self.applied_in_free_motion(row, tree) { row.lambda - row.held } else { row.lambda };
                        if let Some(l) = self.trees.get_mut(tree).and_then(|t| t.links.get_mut(link)) {
                            // The mesh's whole load: its held part is in the joint's generalized force too.
                            l.dyn_.joint_impulse += j * lambda;
                            // A compliant coupling's push is a damper's, as a drive's is: no mesh carries it.
                            if matches!(row.owner, Owner::Coupling(_)) && !matches!(row.kind, Kind::Compliant { .. }) {
                                l.dyn_.mesh_impulse += j * row.lambda;
                            }
                        }
                    }
                    Side::Still => {}
                }
            }
        }
    }

    /// The direction a row's held impulse acted along on `body`, a link `link` of `tree`, as the link's bias force took
    /// it (`held.rs`, `kn-articulation` `dynamics.rs`): a loop joint's linear row at its anchor fixed in the body, where
    /// the position correction left it, about the link's reference point; any other row as it was built, `j`. The row
    /// was built at the free motion's end, its lever there: a rider given the whole impulse at that lever read its
    /// weld's load apart from the link's transmitted force by the held force times the lever's turn (round 13 review,
    /// finding 5).
    fn held_on(&self, row: &Row, body: usize, j: Sv, tree: usize, link: usize) -> Sv {
        let (joint, axis) = match row.owner {
            Owner::Loop { joint, row } => (joint, row),
            Owner::Loose { joint, .. } => (joint, 0),
            _ => return j,
        };
        let (Some(e), Some(l)) = (self.joints.get(joint), self.trees.get(tree).and_then(|t| t.links.get(link))) else {
            return j;
        };
        if axis >= 3 {
            return j;
        }
        let anchor = if body == e.child { e.desc.anchor_child } else { e.desc.anchor_parent };
        let at = self.pose_of(body).transform_point(anchor);
        Sv::new((at - l.dyn_.at).cross(j.lin), j.lin)
    }
}
