//! One substep of the constraint solve: the trees' free motion, the rows built and prepared, the packed and the
//! general solvers taking turns through the warm start, the biased passes, the positions, the projection and the
//! relaxing pass, and the impulses kept.

use rayon::prelude::*;

use kn_articulation::{drives, sleep};
use kn_body::Sv;
use kn_body::profile::phase;

use crate::Scene;
use crate::rows::{Owner, Row, Side};
use crate::solve::first_contact;
use crate::view::View;

/// Trees per task on the thread pool, at least: one, because a tree's cost runs with its links, from one (a wheel)
/// to a thousand (a crane), and twenty cranes' trees in chunks of 64 ran on one thread. Rayon splits the work only
/// as threads ask for it, so a world of small trees is not cut into a task each.
const TREE_CHUNK: usize = 1;

/// Whether a tree's rates, velocities and poses are all finite.
fn finite(t: &kn_articulation::Tree) -> bool {
    t.root_sv.lin.is_finite()
        && t.root_sv.ang.is_finite()
        && t.links
            .iter()
            .all(|l| l.qd.is_finite() && l.v.lin.is_finite() && l.v.ang.is_finite() && l.pose.position.is_finite())
}

impl Scene<'_> {
    /// Integrates the free motion of every awake tree the general solver takes, over the substep, on the thread
    /// pool (each tree on its own).
    fn integrate_trees(&mut self, h: f64) {
        if self.lone.general_trees.is_empty() {
            return;
        }
        let g = self.settings.gravity;
        // The geometric stiffness's armature is set for the world's set substep, so it stays the same whatever the
        // step is split into (`kn-articulation`, `stiff.rs`).
        let base = self.settings.substep_length(self.settings.substeps).value();
        let statics = self.statics;
        phase("free.hold", || self.hold_forces(h));
        let drives = phase("free.drives", || drives(self.joints));
        let general = &self.lone.general_trees;
        let faults = core::sync::atomic::AtomicU64::new(0);
        self.trees.par_iter_mut().enumerate().with_min_len(TREE_CHUNK).for_each(|(ti, t)| {
            if general.binary_search(&ti).is_err() || t.asleep || t.links.is_empty() {
                return;
            }
            for (li, l) in t.links.iter_mut().enumerate() {
                l.dyn_.impulse = Sv::ZERO;
                l.dyn_.joint_impulse = kn_math::DVec3::ZERO;
                l.dyn_.mesh_impulse = kn_math::DVec3::ZERO;
                for r in &mut l.riders {
                    r.impulse = Sv::ZERO;
                }
                let (drive, damping) = drives.get(&(ti, li)).copied().unwrap_or((0.0, 0.0));
                l.dyn_.drive = drive;
                l.dyn_.drive_damping = damping;
            }
            if !t.is_lone() {
                t.set_stiffness_armature(g, base);
            }
            if !t.integrate_free(statics, g, h) {
                // A singular inertia or a state no longer finite: the tree stops where it started, counted.
                t.restore_start(statics);
                sleep(t);
                faults.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
            }
        });
        *self.faults += faults.into_inner();
    }

    /// One substep. The packed solver (lone bodies' contacts) and the general one (every other row) take turns in
    /// each pass; the bodies they share are handed across between them (see `lone.rs`). The general solver's
    /// passes run island by island on the thread pool (`part.rs`), and its per-tree work tree by tree.
    pub fn substep_once(&mut self, h: f64, first: bool, last: bool) {
        phase("sub.free", || self.integrate_trees(h));
        phase("sub.omega", || self.compute_omega());
        self.lone_free(h);
        if first {
            phase("sub.islands", || self.find_islands());
        }
        let mut islands = core::mem::take(&mut self.lone.islands);
        phase("sub.rows", || {
            self.advance_ropes();
            self.build_rows(&mut islands);
        });
        phase("sub.prepare", || {
            self.run_parts(&mut islands, |p, rows, blocks| {
                phase("prep.rows", || {
                    for row in rows.iter_mut() {
                        p.prepare_row(row);
                    }
                    p.coupled_stops(rows);
                });
                // The joint rows' blocks are formed every substep. They were once kept through a step's substeps
                // while the same joint rows stood, the impulses applied through the trees' true responses; but a
                // block aged by a substep's motion is wrong by that motion times its impulses, and near a dependent
                // set of rows (four taut slings) it carried a 576 kg block's slings off at 30 rad/s within two
                // substeps (`kn-physics` test `a_slung_load_holds_at_the_set_substeps`).
                *blocks = phase("prep.blocks", || p.joint_blocks(rows, first_contact(rows)));
            });
        });
        self.lone_begin(first);
        self.lone_hand_out(true);
        phase("sub.biased", || {
            self.run_parts(&mut islands, |p, rows, blocks| {
                p.warm_start(rows);
                p.sweep(rows, blocks, true);
            });
        });
        self.lone_take_back(true);
        self.lone_push();
        phase("sub.positions", || self.integrate_positions(h));
        self.lone_hand_out(false);
        phase("sub.project", || self.run_parts(&mut islands, |p, rows, blocks| p.project(rows, blocks, h)));
        self.lone_take_back(false);
        self.lone_settle();
        self.lone_hand_out(true);
        phase("sub.relax", || self.run_parts(&mut islands, |p, rows, blocks| p.sweep(rows, blocks, false)));
        self.lone_take_back(true);
        phase("sub.momenta", || {
            self.mark_reached(&islands.rows);
            self.keep_momenta(h);
        });
        // Before the impulses are stored: the loop joints still hold what this substep's free motion applied.
        if last {
            self.record_impulses(&islands.rows);
        }
        self.store_impulses(&islands.rows);
        self.lone.islands = islands;
    }

    /// Clears, before a step's substeps, the impulses the last step's rows left on the packed solver's composite
    /// links ([`Tree::rigid`]) and their riders, as [`Scene::integrate_trees`] does each substep for the general
    /// solver's trees: the general rows add their last substep's to them, the packed solver its own at the step's end
    /// (`lone_finish`), and the welds' readout divides them by one substep. Cleared only when the lone bodies were
    /// packed again, they summed over the steps a packing was kept: a weld under a 1 kg cube read `m g`, then three
    /// times it (the round 16 review, finding 2).
    ///
    /// [`Tree::rigid`]: kn_articulation::Tree::rigid
    pub fn clear_rigid_impulses(&mut self) {
        for t in self.trees.iter_mut().filter(|t| t.rigid && !t.asleep) {
            for l in &mut t.links {
                l.dyn_.impulse = Sv::ZERO;
                l.dyn_.joint_impulse = kn_math::DVec3::ZERO;
                l.dyn_.mesh_impulse = kn_math::DVec3::ZERO;
                for r in &mut l.riders {
                    r.impulse = Sv::ZERO;
                }
            }
        }
    }

    /// Every link's operational-space inverse inertia for the substep (`kn-articulation`, `omega.rs`), from its free
    /// motion's articulated quantities, which hold until the next free motion; on the thread pool, tree by tree.
    fn compute_omega(&mut self) {
        let general = &self.lone.general_trees;
        self.trees.par_iter_mut().enumerate().with_min_len(TREE_CHUNK).for_each(|(ti, t)| {
            if !t.asleep && !t.is_lone() && general.binary_search(&ti).is_ok() {
                t.compute_omega();
            }
        });
    }

    /// Moves every awake tree the general solver takes on from its free motion's end by its solved velocities, on
    /// the thread pool (each tree on its own).
    fn integrate_positions(&mut self, h: f64) {
        let (statics, general) = (self.statics, &self.lone.general_trees);
        self.trees.par_iter_mut().enumerate().with_min_len(TREE_CHUNK).for_each(|(ti, t)| {
            if !t.asleep && general.binary_search(&ti).is_ok() {
                t.integrate_positions(statics, h);
            }
        });
    }

    /// Keeps each awake general tree's solved momenta (and a free root's velocities), on the thread pool. A state
    /// the solve left not finite goes no further: the tree stops where the substep started, counted, as a failed
    /// free motion does (the fuzzer found non-finite velocities read out).
    fn keep_momenta(&mut self, h: f64) {
        let (statics, g, general) = (self.statics, self.settings.gravity, &self.lone.general_trees);
        let faults: u64 = self
            .trees
            .par_iter_mut()
            .enumerate()
            .with_min_len(TREE_CHUNK)
            .map(|(ti, t)| {
                if t.asleep || general.binary_search(&ti).is_err() {
                    return 0;
                }
                if t.is_free() {
                    t.root_w = t.root_sv.ang;
                    t.root_v = t.root_sv.lin;
                }
                t.keep_momenta(statics, g, h);
                if finite(t) {
                    0
                } else {
                    t.restore_start(statics);
                    sleep(t);
                    1
                }
            })
            .sum();
        *self.faults += faults;
    }

    /// Marks each free general tree a row of this substep reached from outside ([`Tree::rows_from_outside`]): a row
    /// on one of its links whose other end is not one of its links. A static or sleeping body's side and an unused
    /// side are both [`Side::Still`], so a row is read by what it holds: a contact's two bodies, a loop joint's two, a
    /// rope's ends; a joint's stop, dry friction and a coupling act on joint coordinates, between a link and its
    /// parent, and are always the tree's own.
    ///
    /// [`Tree::rows_from_outside`]: kn_articulation::Tree::rows_from_outside
    fn mark_reached(&mut self, rows: &[Vec<Row>]) {
        for t in self.trees.iter_mut() {
            t.rows_from_outside = false;
        }
        for row in rows.iter().flatten() {
            let mut trees = row.sides.iter().filter_map(|s| match *s {
                Side::Body { tree, .. } => Some(tree),
                _ => None,
            });
            let Some(first) = trees.next() else { continue };
            let one = trees.all(|t| t == first);
            let own = one
                && match row.owner {
                    Owner::Contact { .. } => row.sides.iter().filter(|s| matches!(s, Side::Body { .. })).count() == 2,
                    Owner::Loop { joint, .. } | Owner::Limit { joint, .. } | Owner::JointFriction { joint, .. } => {
                        self.joints.get(joint).is_some_and(|j| self.same_tree(j.parent, j.child))
                    }
                    Owner::Coupling(_) => true,
                    Owner::Rope { .. } => false,
                };
            if !own {
                for s in &row.sides {
                    if let Side::Body { tree, .. } = *s
                        && let Some(t) = self.trees.get_mut(tree)
                    {
                        t.rows_from_outside = true;
                    }
                }
            }
        }
    }

    /// Whether bodies `a` and `b` are both links of one tree.
    fn same_tree(&self, a: usize, b: usize) -> bool {
        let tree = |body: usize| match self.bodies.get(body).map(|x| x.place) {
            Some(kn_body::Place::Link { tree, .. }) => Some(tree),
            _ => None,
        };
        tree(a).is_some_and(|t| tree(b) == Some(t))
    }

    /// Adds the last substep's row impulses to the links and joints they acted on. A force held through the
    /// free motion (a loop joint's, a contact's) is already in its links' bias forces (`held.rs`), so only the rest
    /// is added there.
    fn record_impulses(&mut self, rows: &[Vec<Row>]) {
        for row in rows.iter().flatten() {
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
                            if matches!(row.owner, Owner::Coupling(_)) {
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
        let Owner::Loop { joint, row: axis } = row.owner else { return j };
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
