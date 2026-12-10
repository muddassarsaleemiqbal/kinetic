//! One substep of the constraint solve: the trees' free motion, the rows built and prepared, the packed and the
//! general solvers taking turns through the warm start, the biased passes, the positions, the projection and the
//! relaxing pass, and the impulses kept.

use rayon::prelude::*;

use kn_articulation::{drives, sleep};
use kn_body::Sv;

use crate::Scene;
use crate::block::Block;
use crate::rows::{Owner, Row, Side};
use crate::solve::first_contact;

/// Trees per task on the thread pool.
const TREE_CHUNK: usize = 64;

impl Scene<'_> {
    /// Integrates the free motion of every awake tree the general solver takes, over the substep, on the thread
    /// pool (each tree on its own).
    fn integrate_trees(&mut self, h: f64) {
        if self.lone.general_trees.is_empty() {
            return;
        }
        let g = self.settings.gravity;
        let statics = self.statics;
        let drives = drives(self.joints);
        let general = &self.lone.general_trees;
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
            if !t.integrate_free(statics, g, h) {
                // A singular inertia or a motion too fast to integrate: the tree stops where it started.
                t.restore_start(statics);
                sleep(t);
            }
        });
    }

    /// One substep. The packed solver (lone bodies' contacts) and the general one (every other row) take turns in
    /// each pass; the bodies they share are handed across between them (see `lone.rs`).
    pub fn substep_once(&mut self, h: f64, first: bool, last: bool) {
        self.integrate_trees(h);
        self.lone_free(h);
        // The rows' buffer is kept from substep to substep: growing a new one each time left the allocator
        // holding every discarded block (macOS keeps freed large blocks resident), 1.4 GB for 1,000 boxes.
        let mut rows = core::mem::take(self.row_buffer);
        self.build_rows(&mut rows);
        for row in &mut rows {
            self.prepare_row(row);
        }
        let blocks = self.blocks_for(&rows, first);
        self.lone_begin(first);
        self.lone_hand_out(true);
        self.warm_start(&rows);
        self.sweep(&mut rows, &blocks, true);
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
        self.project(&rows, &blocks, h);
        self.lone_take_back(false);
        self.lone_settle();
        self.lone_hand_out(true);
        self.sweep(&mut rows, &blocks, false);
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
        self.store_impulses(&rows);
        if last {
            self.record_impulses(&rows);
        }
        *self.row_buffer = rows;
        self.block_cache.1 = blocks;
    }

    /// The joint rows' blocks: formed on the step's first substep and kept through its others while the same
    /// joint rows stand, as the contacts keep their masses for the step (`lone/constraint.rs`, Box2D v3).
    /// The impulses are still applied through the trees' true responses, so a block whose matrix has aged by a
    /// substep's motion misses by that change times its impulse's, which the position projection takes out; and
    /// forming it was most of a 50-link chain's dry friction (150 rows, 150 tree passes a substep).
    fn blocks_for(&mut self, rows: &[Row], first: bool) -> Vec<Block> {
        let count = first_contact(rows);
        let owners: Vec<Owner> = rows.iter().take(count).map(|r| r.owner).collect();
        let (kept_owners, kept) = core::mem::take(self.block_cache);
        if !first && kept_owners == owners {
            self.block_cache.0 = kept_owners;
            return kept;
        }
        self.block_cache.0 = owners;
        self.joint_blocks(rows, count)
    }

    /// Adds the last substep's row impulses to the links and joints they acted on.
    fn record_impulses(&mut self, rows: &[Row]) {
        for row in rows {
            for s in &row.sides {
                match *s {
                    Side::Body { tree, link, j } => {
                        if let Some(l) = self.trees.get_mut(tree).and_then(|t| t.links.get_mut(link)) {
                            l.dyn_.impulse += j * row.lambda;
                        }
                    }
                    Side::Dof { tree, link, j } => {
                        if let Some(l) = self.trees.get_mut(tree).and_then(|t| t.links.get_mut(link)) {
                            l.dyn_.joint_impulse += j * row.lambda;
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
