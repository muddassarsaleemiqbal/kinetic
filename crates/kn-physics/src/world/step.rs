//! One step: detect contacts, then substeps of dynamics, constraint solving and integration, then the readout,
//! breaking and sleeping.

use rayon::prelude::*;

use super::{Place, World};
use crate::articulation::Tree;
use crate::profile::phase;
use crate::spatial::Sv;

/// A tree whose every point moves slower than this (m/s) ...
const SLEEP_SPEED: f64 = 0.05;
/// ... for this long (s) falls asleep.
const SLEEP_TIME: f64 = 0.5;
/// An awake body touching a sleeping one faster than this (m/s) wakes it.
const WAKE_SPEED: f64 = 0.1;

/// The most a joint may turn in one substep, in radians.
const MAX_TURN: f64 = 0.25;
/// The most a step's substeps are multiplied by.
const MAX_SPLIT: usize = 16;
/// Trees per task on the thread pool.
const TREE_CHUNK: usize = 64;

impl World {
    pub(crate) fn step_once(&mut self) {
        let pairs = phase("broad", || self.broad_phase());
        phase("narrow", || self.narrow_phase(&pairs));
        // Nothing asleep, nothing to wake: a settling pile is all awake until its islands fall asleep together.
        if self.trees.par_iter().with_min_len(TREE_CHUNK * 4).any(|t| t.asleep) {
            phase("wake", || {
                phase("wake.touched", || self.wake_touched());
                phase("wake.islands", || self.wake_islands());
            });
        }
        phase("plan", || {
            phase("plan.lone", || self.plan_lone());
            phase("plan.gather", || self.lone_gather());
        });
        self.substeps_now = self.substeps_needed();
        let h = self.substep();
        let n = self.substeps_now;
        phase("substeps", || {
            if self.lone_alone() {
                self.lone_steps(n);
                self.row_buffer.clear();
                self.block_cache = (Vec::new(), Vec::new());
            } else {
                for k in 0..n {
                    self.substep_once(h, k == 0, k + 1 == n);
                }
            }
        });
        phase("finish", || self.finish_step(h));
        phase("sleep", || self.update_sleep());
        self.steps += 1;
    }

    /// The step's end: the lone bodies' impulses and states kept and every tree's applied forces cleared (in one
    /// pass over the trees, `lone_finish`), the joints' loads read, the general trees' velocities synchronised, and
    /// members broken.
    fn finish_step(&mut self, h: f64) {
        phase("finish.store", || self.lone_store());
        phase("finish.lone", || self.lone_finish());
        phase("finish.loads", || self.read_loads(h));
        let statics = core::mem::take(&mut self.statics);
        let general = core::mem::take(&mut self.lone.general_trees);
        for &ti in &general {
            if let Some(t) = self.trees.get_mut(ti)
                && !t.asleep
            {
                t.sync_velocities(&statics);
            }
        }
        self.lone.general_trees = general;
        self.statics = statics;
        self.break_members();
    }

    /// The settings' substeps, or more so that no joint or free body turns more than [`MAX_TURN`] in a
    /// substep: the contacts and joint rows are solved at the substep's start configuration, which is only valid
    /// while it changes little (a whipping chain's tip turns at thousands of rad/s). At most [`MAX_SPLIT`] times
    /// the settings' count.
    fn substeps_needed(&self) -> usize {
        let base = self.settings.substeps.max(1);
        let fastest = self
            .trees
            .par_iter()
            .with_min_len(TREE_CHUNK * 4)
            .filter(|t| !t.asleep)
            .map(|t| t.links.iter().map(|l| l.qd.length()).chain([t.root_w.length()]).fold(0.0, kn_math::det::max))
            .reduce(|| 0.0, kn_math::det::max);
        let wanted = fastest * self.settings.step.value() / MAX_TURN;
        let mut n = base;
        while f64::from(u32::try_from(n).unwrap_or(u32::MAX)) < wanted && n < base * MAX_SPLIT {
            n += base;
        }
        n
    }

    /// Integrates the free motion of every awake tree the general solver takes, over the substep, on the thread
    /// pool (each tree on its own).
    fn integrate_trees(&mut self, h: f64) {
        if self.lone.general_trees.is_empty() {
            return;
        }
        let g = self.settings.gravity;
        let statics = core::mem::take(&mut self.statics);
        let drives = self.drives();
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
            if !t.integrate_free(&statics, g, h) {
                // A singular inertia or a motion too fast to integrate: the tree stops where it started.
                t.restore_start(&statics);
                sleep(t);
            }
        });
        self.statics = statics;
    }

    /// One substep. The packed solver (lone bodies' contacts) and the general one (every other row) take turns in
    /// each pass; the bodies they share are handed across between them (see `world/lone.rs`).
    fn substep_once(&mut self, h: f64, first: bool, last: bool) {
        self.integrate_trees(h);
        self.lone_free(h);
        // The rows' buffer is kept from substep to substep: growing a new one each time left the allocator
        // holding every discarded block (macOS keeps freed large blocks resident), 1.4 GB for 1,000 boxes.
        let mut rows = core::mem::take(&mut self.row_buffer);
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
        let statics = core::mem::take(&mut self.statics);
        for &ti in &self.lone.general_trees {
            if let Some(t) = self.trees.get_mut(ti)
                && !t.asleep
            {
                t.integrate_positions(&statics, h);
            }
        }
        self.statics = statics;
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
        self.row_buffer = rows;
        self.block_cache.1 = blocks;
    }

    /// The joint rows' blocks: formed on the step's first substep and kept through its others while the same
    /// joint rows stand, as the contacts keep their masses for the step (`world/lone/constraint.rs`, Box2D v3).
    /// The impulses are still applied through the trees' true responses, so a block whose matrix has aged by a
    /// substep's motion misses by that change times its impulse's, which the position projection takes out; and
    /// forming it was most of a 50-link chain's dry friction (150 rows, 150 tree passes a substep).
    fn blocks_for(&mut self, rows: &[super::rows::Row], first: bool) -> Vec<super::block::Block> {
        let count = super::solve::first_contact(rows);
        let owners: Vec<super::rows::Owner> = rows.iter().take(count).map(|r| r.owner).collect();
        let (kept_owners, kept) = core::mem::take(&mut self.block_cache);
        if !first && kept_owners == owners {
            self.block_cache.0 = kept_owners;
            return kept;
        }
        self.block_cache.0 = owners;
        self.joint_blocks(rows, count)
    }

    /// Each driven joint's drive and its damping, by (tree, link).
    fn drives(&self) -> std::collections::BTreeMap<(usize, usize), (f64, f64)> {
        self.joints
            .iter()
            .filter_map(|j| match j.place {
                super::JointPlace::Tree { tree, link } if j.drive != 0.0 || j.drive_damping != 0.0 => {
                    Some(((tree, link), (j.drive, j.drive_damping)))
                }
                _ => None,
            })
            .collect()
    }

    /// Wakes sleeping trees that an awake, moving body touches, and the neighbours of trees woken last step.
    fn wake_touched(&mut self) {
        let world: &Self = self;
        let wake: Vec<usize> = world
            .contacts
            .pairs()
            .par_iter()
            .with_min_len(512)
            .flat_map_iter(|pair| {
                let (a, b) = (pair.a, pair.b);
                let (na, nb) = (world.now(a), world.now(b));
                [(na, nb), (nb, na)].into_iter().filter_map(move |(me, other)| {
                    let (me_tree, other_tree) = (me.tree?, other.tree?);
                    let other_awake = other.awake && world.trees.get(other_tree).is_some_and(|t| t.still_time == 0.0);
                    (!me.awake && other_awake && other.v.length() + other.w.length() > WAKE_SPEED).then_some(me_tree)
                })
            })
            .collect();
        for t in wake {
            if let Some(t) = self.trees.get_mut(t) {
                t.asleep = false;
                t.still_time = 0.0;
            }
        }
    }

    pub(crate) fn tree_of(&self, body: usize) -> Option<usize> {
        match self.bodies.get(body)?.place {
            Place::Link { tree, .. } => Some(tree),
            _ => None,
        }
    }

    /// Islands still for long enough fall asleep together, unless a joint drive holds them awake. Each pass over
    /// the trees runs on the thread pool, and only the islands' flags are gathered in order.
    fn update_sleep(&mut self) {
        let dt = self.settings.step.value();
        // Each awake tree's fastest point: moving, or still enough to count towards sleep.
        // And whether it would be changed by the pass below for an island-less step (a still time to reset, or no
        // links and awake). A packed tree's were found as the step's end wrote it (`lone_finish`), and nothing has
        // touched it since; the others' are found here.
        let pre = core::mem::take(&mut self.lone.speeds);
        let index = &self.lone.index;
        let (fast, stale): (Vec<Option<bool>>, Vec<bool>) = self
            .trees
            .par_iter()
            .enumerate()
            .with_min_len(TREE_CHUNK * 4)
            .map(|(ti, t)| match (index.get(ti), pre.get(ti)) {
                (Some(&i), Some(&known)) if i != super::lone::STILL => known,
                _ => speed(t),
            })
            .unzip();
        self.lone.speeds = pre;
        // Every awake tree moving: every island with one is moving, so none is still and none falls asleep, and its
        // islands need not be found (a settling pile's first steps).
        // (A tree of no links is an island of its own with nothing moving it, and sleeps, as below.)
        // A settling pile's trees already have no still time, and the pass is skipped.
        if fast.iter().flatten().all(|&f| f) {
            if stale.iter().any(|&s| s) {
                self.trees.par_iter_mut().with_min_len(TREE_CHUNK * 4).for_each(|t| {
                    if t.links.is_empty() {
                        sleep(t);
                    } else if !t.asleep {
                        t.still_time = 0.0;
                    }
                });
            }
            self.awake_trees = fast.iter().flatten().count();
            self.trees_counted = self.trees.len();
            return;
        }
        let islands = phase("sleep.islands", || self.islands());
        let driven: Vec<usize> = self.drives().keys().filter_map(|k| islands.get(k.0).copied()).collect();
        // Each awake tree's island and whether its fastest point or a drive moves it.
        let awake: Vec<Option<(usize, bool)>> = fast
            .par_iter()
            .zip(&islands)
            .with_min_len(TREE_CHUNK * 4)
            .map(|(f, &island)| f.map(|f| (island, f || driven.contains(&island))))
            .collect();
        let mut moving = vec![false; self.trees.len()];
        for &(island, fast) in awake.iter().flatten() {
            if fast && let Some(m) = moving.get_mut(island) {
                *m = true;
            }
        }
        // Each awake tree's time still, and then each island that has a tree not yet still for long enough.
        let still: Vec<Option<(usize, f64)>> = self
            .trees
            .par_iter_mut()
            .zip(&awake)
            .with_min_len(TREE_CHUNK * 4)
            .map(|(t, a)| {
                let &(island, _) = a.as_ref()?;
                t.still_time = if moving.get(island).copied().unwrap_or(true) { 0.0 } else { t.still_time + dt };
                Some((island, t.still_time))
            })
            .collect();
        let mut ready = vec![true; self.trees.len()];
        for &(island, time) in still.iter().flatten() {
            if time < SLEEP_TIME
                && let Some(r) = ready.get_mut(island)
            {
                *r = false;
            }
        }
        // The islands ready fall asleep, and the trees left awake are counted, in one pass.
        let (awake, fell) = self
            .trees
            .par_iter_mut()
            .zip(&islands)
            .with_min_len(TREE_CHUNK * 4)
            .map(|(t, &island)| {
                let falls = !t.asleep && ready.get(island).copied().unwrap_or(false);
                if falls {
                    sleep(t);
                }
                (usize::from(!t.asleep), falls)
            })
            .reduce(|| (0, false), |a, b| (a.0 + b.0, a.1 || b.1));
        self.awake_trees = awake;
        // A tree fallen asleep has its velocities zeroed: the packed state no longer matches it.
        if fell {
            self.lone.resident = false;
        }
        self.trees_counted = self.trees.len();
    }

    /// Wakes every tree whose island has an awake tree.
    fn wake_islands(&mut self) {
        let islands = self.islands();
        let asleep: Vec<bool> = self.trees.par_iter().with_min_len(TREE_CHUNK * 4).map(|t| t.asleep).collect();
        let mut awake = vec![false; self.trees.len()];
        for (&island, &asleep) in islands.iter().zip(&asleep) {
            if !asleep && let Some(a) = awake.get_mut(island) {
                *a = true;
            }
        }
        self.trees.par_iter_mut().zip(&islands).with_min_len(TREE_CHUNK * 4).for_each(|(t, &island)| {
            if t.asleep && awake.get(island).copied().unwrap_or(false) {
                t.asleep = false;
                t.still_time = 0.0;
            }
        });
    }
}

/// Whether a tree is awake and its fastest point moves at [`SLEEP_SPEED`] or more (`None` if it is asleep or has no
/// links), and whether the sleep update's island-less pass would change it (a still time to reset, or no links and
/// awake).
pub(crate) fn speed(t: &Tree) -> (Option<bool>, bool) {
    let fast = (!t.asleep && !t.links.is_empty()).then(|| {
        t.links
            .iter()
            .enumerate()
            .map(|(i, l)| t.point_velocity(i, l.pose.position).length() + l.v.ang.length())
            .fold(0.0, kn_math::det::max)
            >= SLEEP_SPEED
    });
    (fast, !t.asleep && (t.links.is_empty() || t.still_time != 0.0))
}

/// Puts a tree to sleep: still, and skipped by the solver until something wakes it.
pub(crate) fn sleep(t: &mut Tree) {
    t.asleep = true;
    t.root_w = kn_math::DVec3::ZERO;
    t.root_v = kn_math::DVec3::ZERO;
    t.root_sv = Sv::ZERO;
    for l in &mut t.links {
        l.qd = kn_math::DVec3::ZERO;
        l.v = Sv::ZERO;
    }
}
