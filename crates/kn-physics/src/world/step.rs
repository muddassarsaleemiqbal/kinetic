//! One step: detect contacts, then substeps of dynamics, constraint solving and integration, then the readout,
//! breaking and sleeping.

use rayon::prelude::*;

use super::World;
use kn_articulation::{sleep, speed};
use kn_body::Place;
use kn_body::profile::phase;

/// A tree slower than [`kn_articulation::SLEEP_SPEED`] for this long (s) falls asleep.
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
            phase("plan.lone", || self.scene().plan_lone());
            phase("plan.gather", || self.scene().lone_gather());
        });
        self.substeps_now = self.substeps_needed();
        phase("substeps", || {
            if self.scene().lone_alone() {
                let n = self.substeps_now;
                self.rescale_impulses(self.settings.substep_length(n).value());
                self.scene().lone_steps(n);
                self.row_buffer.clear();
            } else {
                self.general_substeps();
            }
        });
        let h = self.settings.substep_length(self.substeps_now).value();
        phase("finish", || self.finish_step(h));
        phase("sleep", || self.update_sleep());
        self.steps += 1;
    }

    /// The step's substeps through the general solver. After each, the substeps still to come are split finer
    /// (halved, so the step still ends on a whole substep) while the loops' tension asks for more
    /// ([`World::loop_frequency`]): a load taken up in the step's first substep pulls its slings' links hard from
    /// then on, and the four substeps of a 60 Hz step at the count chosen before it carried them off before the
    /// next step could choose more. Joint rates are left to the next step, as before: splitting for them too took
    /// a 50-link chain with dry friction from 5.1 to 7.0 substeps a step.
    fn general_substeps(&mut self) {
        let cap = self.settings.substeps.max(1) * MAX_SPLIT;
        let mut n = self.substeps_now;
        let mut done = 0;
        while done < n {
            let h = self.settings.substep_length(n).value();
            self.rescale_impulses(h);
            self.scene().substep_once(h, done == 0, done + 1 == n);
            done += 1;
            if done < n {
                let needed = self.substeps_for(self.loop_frequency());
                while n < needed && n * 2 <= cap {
                    n *= 2;
                    done *= 2;
                }
                self.substeps_now = n;
            }
        }
    }

    /// Scales the kept contact, limit and coupling impulses, which warm-start the next substep, from the substep
    /// length they were solved at to `h`'s: an impulse is a force times its substep, so a contact's impulse from a
    /// substep of 1/240 s carried into one of 1/480 s pushed with twice its force. The substep count changes from
    /// step to step with the joints' rates, and within a step with the loops' tension. A loop joint's linear
    /// impulses keep their own length (`lambda_step`) and are left alone.
    fn rescale_impulses(&mut self, h: f64) {
        let old = self.impulse_step;
        self.impulse_step = h;
        if old <= 0.0 || old == h {
            return;
        }
        let ratio = h / old;
        for p in self.contacts.points_mut() {
            p.lambda_n *= ratio;
            p.lambda_t = p.lambda_t.map(|t| t * ratio);
        }
        for j in &mut self.joints {
            for l in j.lambda.iter_mut().skip(3) {
                *l *= ratio;
            }
        }
        for c in &mut self.couplings {
            c.lambda *= ratio;
        }
    }

    /// The step's end: the lone bodies' impulses and states kept and every tree's applied forces cleared (in one
    /// pass over the trees, `lone_finish`), the joints' loads read, the general trees' velocities synchronised, and
    /// members broken.
    fn finish_step(&mut self, h: f64) {
        phase("finish.store", || self.scene().lone_store());
        phase("finish.lone", || self.scene().lone_finish());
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
    /// while it changes little (a whipping chain's tip turns at thousands of rad/s). Nor may a light link pulled
    /// through a loop swing through more than that in a substep at its tension's frequency (see
    /// [`World::loop_frequency`]). At most [`MAX_SPLIT`] times the settings' count.
    fn substeps_needed(&self) -> usize {
        let fastest = self
            .trees
            .par_iter()
            .with_min_len(TREE_CHUNK * 4)
            .filter(|t| !t.asleep)
            .map(|t| t.links.iter().map(|l| l.qd.length()).chain([t.root_w.length()]).fold(0.0, kn_math::det::max))
            .reduce(|| 0.0, kn_math::det::max);
        self.substeps_for(fastest).max(self.substeps_for(self.loop_frequency()))
    }

    /// The settings' substeps, or more so that something turning at `rate` (rad/s) turns at most [`MAX_TURN`] a
    /// substep; at most [`MAX_SPLIT`] times the settings' count.
    fn substeps_for(&self, rate: f64) -> usize {
        let base = self.settings.substeps.max(1);
        let wanted = rate * self.settings.step.value() / MAX_TURN;
        let mut n = base;
        while f64::from(u32::try_from(n).unwrap_or(u32::MAX)) < wanted && n < base * MAX_SPLIT {
            n += base;
        }
        n
    }

    /// The highest frequency, in rad/s, at which a link swings under a loop joint's tension: `ω² = T / (m L)`, `T`
    /// the joint's force over the last substep, `m` its least effective mass along its rows (the light link's
    /// transverse mass at the anchor) and `L` the shortest lever from a link's own joint to the anchor. That is the
    /// tension's transverse stiffness `T / L` (its geometric stiffness) on that mass. Its forces are held through
    /// the free motion (`kn-constraint`, `held.rs`), but the rows still correct each substep's error explicitly, so
    /// the swing grows once it turns through much more than [`MAX_TURN`] a substep (Andrews, Teichmann and Kry,
    /// "Geometric stiffness for real-time constrained multibody dynamics", 2017): four slings of 1 kg links under a
    /// 576 kg block held from 480 Hz up, and two at 2.8 kN each blew up at 240 Hz.
    fn loop_frequency(&self) -> f64 {
        self.joints
            .iter()
            .filter(|j| j.place == kn_articulation::JointPlace::Loop && j.lambda_step > 0.0 && j.loop_mass > 0.0)
            .filter_map(|j| {
                let [x, y, z, ..] = j.lambda;
                let tension = kn_math::det::sqrt(x * x + y * y + z * z) / j.lambda_step;
                let lever = [(j.child, j.desc.anchor_child), (j.parent, j.desc.anchor_parent)]
                    .into_iter()
                    .filter_map(|(body, anchor)| self.lever(body, anchor))
                    .fold(f64::INFINITY, kn_math::det::min);
                (lever.is_finite() && lever > 0.0).then(|| kn_math::det::sqrt(tension / (j.loop_mass * lever)))
            })
            .fold(0.0, kn_math::det::max)
    }

    /// The lever about which a loop joint's tension swings a link: the distance from the link's own joint to the
    /// point `anchor` on it (body frame), across a hinge's axis. `None` for a root, and for a link whose joint does not
    /// let it swing (a slider or a weld), which the tension only pulls along: a pinned cylinder's rod meets its loop pin
    /// on its own slider's axis, and that distance, rounding at 1e-17 m, read as a swing of 1e9 rad/s and split scene
    /// A's every step sixteen times.
    fn lever(&self, body: usize, anchor: kn_math::DVec3) -> Option<f64> {
        let Some(Place::Link { tree, link }) = self.bodies.get(body).map(|b| b.place) else { return None };
        let l = self.trees.get(tree)?.links.get(link)?;
        let (_, desc) = l.joint?;
        let d = anchor - desc.anchor_child;
        let lever = match desc.kind {
            kn_articulation::JointKind::Hinge { .. } => {
                let axis = desc.frame_child * kn_math::DVec3::X;
                (d - axis * d.dot(axis)).length()
            }
            kn_articulation::JointKind::Ball => d.length(),
            kn_articulation::JointKind::Slider { .. } | kn_articulation::JointKind::Fixed => return None,
        };
        // A lever of rounding's size is none: the tension passes through the joint.
        (lever > 1e-9).then_some(lever)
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
                (Some(&i), Some(&known)) if i != kn_constraint::STILL => known,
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
        let driven: Vec<usize> =
            kn_articulation::drives(&self.joints).keys().filter_map(|k| islands.get(k.0).copied()).collect();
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
