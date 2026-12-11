//! One substep of the constraint solve: the trees' free motion, the rows built and prepared, the packed and the
//! general solvers taking turns through the warm start, the biased passes, the positions, the projection and the
//! relaxing pass, and the impulses kept.

use rayon::prelude::*;

use kn_articulation::{drives, sleep};
use kn_body::Sv;
use kn_body::profile::phase;

use crate::Scene;
use crate::block::Block;
use crate::rows::{Owner, Row, Side};
use crate::solve::first_contact;

/// Trees per task on the thread pool.
const TREE_CHUNK: usize = 64;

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
        self.hold_forces(h);
        let drives = drives(self.joints);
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
    /// each pass; the bodies they share are handed across between them (see `lone.rs`).
    pub fn substep_once(&mut self, h: f64, first: bool, last: bool) {
        phase("sub.free", || self.integrate_trees(h));
        self.lone_free(h);
        // The rows' buffer is kept from substep to substep: growing a new one each time left the allocator
        // holding every discarded block (macOS keeps freed large blocks resident), 1.4 GB for 1,000 boxes.
        let mut rows = core::mem::take(self.row_buffer);
        phase("sub.rows", || self.build_rows(&mut rows));
        phase("sub.prepare", || {
            for row in &mut rows {
                self.prepare_row(row);
            }
        });
        let blocks = phase("sub.blocks", || self.blocks_for(&rows));
        let clusters = phase("sub.clusters", || self.contact_clusters(&rows));
        self.lone_begin(first);
        self.lone_hand_out(true);
        phase("sub.warm", || self.warm_start(&rows));
        phase("sub.biased", || self.sweep(&mut rows, (&blocks, &clusters), true));
        self.lone_take_back(true);
        self.lone_push();
        let statics = self.statics;
        for &ti in &self.lone.general_trees {
            if let Some(t) = self.trees.get_mut(ti)
                && !t.asleep
            {
                t.integrate_positions(statics, h);
            }
        }
        self.lone_hand_out(false);
        phase("sub.project", || {
            self.project(&rows, &blocks, h);
            self.project_clusters(&rows, &clusters, h, crate::solve::contact_soft(h).bias_rate);
        });
        self.lone_take_back(false);
        self.lone_settle();
        self.lone_hand_out(true);
        phase("sub.relax", || self.sweep(&mut rows, (&blocks, &clusters), false));
        self.lone_take_back(true);
        for &ti in &self.lone.general_trees {
            if let Some(t) = self.trees.get_mut(ti)
                && !t.asleep
                && t.is_free()
            {
                t.root_w = t.root_sv.ang;
                t.root_v = t.root_sv.lin;
            }
        }
        let (statics, g) = (self.statics, self.settings.gravity);
        for &ti in &self.lone.general_trees {
            if let Some(t) = self.trees.get_mut(ti)
                && !t.asleep
            {
                phase("sub.momenta", || t.keep_momenta(statics, g));
                // A state the solve left not finite goes no further: the tree stops where the substep started,
                // counted, as a failed free motion does (the fuzzer found non-finite velocities read out).
                if !finite(t) {
                    t.restore_start(statics);
                    sleep(t);
                    *self.faults += 1;
                }
            }
        }
        // Before the impulses are stored: the loop joints still hold what this substep's free motion applied.
        if last {
            self.record_impulses(&rows);
        }
        self.store_impulses(&rows);
        *self.row_buffer = rows;
    }

    /// The joint rows' blocks, formed every substep. They were once kept through a step's substeps while the same
    /// joint rows stood, the impulses applied through the trees' true responses; but a block aged by a substep's
    /// motion is wrong by that motion times its impulses, and near a dependent set of rows (four taut slings) it
    /// carried a 576 kg block's slings off at 30 rad/s within two substeps (`kn-physics` test
    /// `a_slung_load_holds_at_any_step`). Forming them costs a 50-link chain with dry friction 13 % more.
    fn blocks_for(&mut self, rows: &[Row]) -> Vec<Block> {
        self.joint_blocks(rows, first_contact(rows))
    }

    /// Adds the last substep's row impulses to the links and joints they acted on. A force held through the
    /// free motion (a loop joint's, a contact's) is already in its links' bias forces (`held.rs`), so only the rest
    /// is added there.
    fn record_impulses(&mut self, rows: &[Row]) {
        for row in rows {
            for s in &row.sides {
                match *s {
                    Side::Body { tree, link, j } => {
                        let lambda =
                            if self.applied_in_free_motion(row, tree) { row.lambda - row.held } else { row.lambda };
                        if let Some(l) = self.trees.get_mut(tree).and_then(|t| t.links.get_mut(link)) {
                            l.dyn_.impulse += j * lambda;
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
}
