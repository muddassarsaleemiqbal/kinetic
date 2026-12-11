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
const MAX_TURN: f64 = kn_articulation::MAX_TURN;
/// The most a step's substeps are multiplied by.
const MAX_SPLIT: usize = 16;
/// Trees per task on the thread pool.
const TREE_CHUNK: usize = 64;

impl World {
    pub(crate) fn step_once(&mut self) {
        let dt = self.settings.step.value();
        let pairs = phase("broad", || self.broad_phase(dt));
        phase("narrow", || self.narrow_phase(&pairs, dt));
        // Nothing asleep, nothing to wake: a settling pile is all awake until its islands fall asleep together.
        if self.trees.par_iter().with_min_len(TREE_CHUNK * 4).any(|t| t.asleep) {
            // A tree woken here has its contacts already: a sleeping body keeps its pairs with the ground and with
            // other sleepers (`kn-contact`, `Broad::pairs`), and the island it wakes with is joined through them.
            phase("wake", || {
                phase("wake.touched", || self.wake_touched());
                phase("wake.islands", || self.wake_islands());
            });
        }
        self.plan();
        phase("loops", || self.raise_loop_design());
        self.substeps_now = self.substeps_needed();
        if kn_math::profile::ENABLED {
            self.profile_split();
        }
        let base = self.settings.substeps.max(1);
        let groups = (self.substeps_now / base).max(1);
        let h = self.settings.substep_length(self.substeps_now).value();
        phase("substeps", || {
            for group in 0..groups {
                if group > 0 {
                    let short = dt / f64::from(u32::try_from(groups).unwrap_or(1));
                    phase("regroup", || self.find_contacts_again(short));
                }
                self.substep_group(base, h, group + 1 == groups);
            }
        });
        phase("finish", || self.finish_step(h));
        phase("sleep", || self.update_sleep());
        self.steps += 1;
    }

    /// Sorts the step's pairs between the packed and the general solvers and reads the packed bodies.
    fn plan(&mut self) {
        phase("plan", || {
            phase("plan.lone", || self.scene().plan_lone());
            phase("plan.gather", || self.scene().lone_gather());
        });
    }

    /// Finds the contacts again within a step split into groups of the set substeps ([`World::substeps_needed`]):
    /// the packed bodies' state and impulses are written back, the contacts found out to where the bodies can close
    /// in a group's time `dt`, and the pairs sorted between the solvers again. A step split `k` ways is split because
    /// something turns `k` times as far in it as the set substeps resolve; the contacts found at its start, each
    /// with its normal fixed in world axes and its anchors on the bodies, held for the whole step, so a contact
    /// between two links that had turned a radian since pushed along a normal and between points that no longer
    /// faced each other. A whipping chain's links striking each other gained up to 160 J a step of its 10 kJ so;
    /// found again for each group, as `k` shorter steps would find them, none does.
    fn find_contacts_again(&mut self, dt: f64) {
        self.scene().lone_store();
        self.scene().lone_sync();
        let pairs = phase("broad", || self.broad_phase(dt));
        phase("narrow", || self.narrow_phase(&pairs, dt));
        self.plan();
    }

    /// A group of `n` substeps of length `h`: the packed solver's alone when it has the step to itself, else the
    /// general solver's with the packed one's turns; `last` if it ends the step. The loops' armature, set before
    /// the step from their weight shares ([`World::raise_loop_design`]), slows the links a loop's tension swings to
    /// what the set substeps resolve. The steps were once split finer within the step while the loops' measured
    /// tension swung a link faster than `MAX_TURN` a substep, and scene A ran 10 to 13 substeps a step for its
    /// slings and pinned rods; that tension also counted the slings' self-stress, which split a 4.6 t load's steps
    /// fourfold where the armature alone held it within 1 mJ.
    fn substep_group(&mut self, n: usize, h: f64, last: bool) {
        if self.scene().lone_alone() {
            self.rescale_impulses(h);
            self.scene().lone_steps(n);
            return;
        }
        for done in 0..n {
            self.rescale_impulses(h);
            self.scene().substep_once(h, done == 0, last && done + 1 == n);
        }
    }

    /// Scales the kept contact, limit and coupling impulses, which warm-start the next substep, from the substep
    /// length they were solved at to `h`'s: an impulse is a force times its substep, so a contact's impulse from a
    /// substep of 1/240 s carried into one of 1/480 s pushed with twice its force. The substep count changes from
    /// step to step with the joints' rates. A loop joint's linear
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
            p.held_n *= ratio;
            p.held_t = p.held_t.map(|t| t * ratio);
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
        // Each general tree's velocities from its own state alone: side by side.
        let general = self.general_mask();
        let statics = &self.statics;
        self.trees.par_iter_mut().zip(&general).with_min_len(super::readout::TREES_A_TASK).for_each(|(t, &g)| {
            if g && !t.asleep {
                t.sync_velocities(statics);
            }
        });
        self.break_members();
    }

    /// The settings' substeps, or more so that no joint or free body turns more than [`MAX_TURN`] in a
    /// substep: the contacts and joint rows are solved at the substep's start configuration, which is only valid
    /// while it changes little (a whipping chain's tip turns at thousands of rad/s), and the free motion's
    /// Runge-Kutta step turns a body with an error of about `(ω h)⁵ / 120`, under 1e-6 at that turn. At most
    /// [`MAX_SPLIT`] times the settings' count.
    ///
    /// A shaft spinning on its own axis that nothing touches is left out (see [`turning`]): scene A's two pump
    /// rotors, 150 rad/s on their hinges, split every step of the whole machine three ways.
    fn substeps_needed(&self) -> usize {
        let base = self.settings.substeps.max(1);
        let plain = self
            .trees
            .par_iter()
            .with_min_len(TREE_CHUNK * 4)
            .filter(|t| !t.asleep)
            .map(|t| t.links.iter().map(|l| l.qd.length()).chain([t.root_w.length()]).fold(0.0, kn_math::det::max))
            .reduce(|| 0.0, kn_math::det::max);
        if self.substeps_for(plain) == base {
            return base;
        }
        // Something turns fast enough to split the step: unless it is a shaft spinning on its own axis that nothing
        // touches. Found only then, so a pile of 80,000 boxes pays nothing for it.
        let read = self.read_bodies();
        let fastest = self
            .trees
            .par_iter()
            .with_min_len(TREE_CHUNK * 4)
            .filter(|t| !t.asleep)
            .map(|t| turning(t, &read))
            .reduce(|| 0.0, kn_math::det::max);
        self.substeps_for(fastest)
    }

    /// Hands the step's substeps to the profile, and when the step was split, the tree that split it.
    fn profile_split(&self) {
        kn_math::profile::count("world: steps", 1);
        kn_math::profile::count("world: substeps", u64::try_from(self.substeps_now).unwrap_or(0));
        if self.substeps_now <= self.settings.substeps.max(1) {
            return;
        }
        let read = self.read_bodies();
        let fastest = self
            .trees
            .iter()
            .enumerate()
            .filter(|(_, t)| !t.asleep)
            .map(|(i, t)| (turning(t, &read), i, t.links.len()))
            .fold((0.0, 0, 0), |a, b| if b.0 > a.0 { b } else { a });
        kn_math::profile::count(&format!("world: split by tree {} ({} links)", fastest.1, fastest.2), 1);
    }

    /// Each body, whether a contact, a loop joint or a rope reads its pose within the step.
    fn read_bodies(&self) -> Vec<bool> {
        let mut read = vec![false; self.bodies.len()];
        let mut mark = |b: usize| {
            if let Some(slot) = read.get_mut(b) {
                *slot = true;
            }
        };
        for p in self.contacts.pairs() {
            mark(p.a);
            mark(p.b);
        }
        for j in self.joints.iter().filter(|j| j.place == kn_articulation::JointPlace::Loop) {
            mark(j.parent);
            mark(j.child);
        }
        for r in &self.ropes {
            for n in &r.nodes {
                mark(n.body);
            }
        }
        read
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

    /// Wakes sleeping trees that an awake, moving body touches, and the neighbours of trees woken last step; whether
    /// it woke any.
    fn wake_touched(&mut self) -> bool {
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
        let woke = !wake.is_empty();
        for t in wake {
            if let Some(t) = self.trees.get_mut(t) {
                t.asleep = false;
                t.still_time = 0.0;
            }
        }
        woke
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
            self.awake_links =
                self.trees.iter().zip(&fast).filter(|(_, f)| f.is_some()).map(|(t, _)| t.links.len()).sum();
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
                (if t.asleep { 0 } else { t.links.len() }, falls)
            })
            .reduce(|| (0, false), |a, b| (a.0 + b.0, a.1 || b.1));
        self.awake_links = awake;
        // A tree fallen asleep has its velocities zeroed: the packed state no longer matches it.
        if fell {
            self.lone.resident = false;
        }
        self.trees_counted = self.trees.len();
    }

    /// Wakes every tree whose island has an awake tree; whether it woke any.
    fn wake_islands(&mut self) -> bool {
        let islands = self.islands();
        let asleep: Vec<bool> = self.trees.par_iter().with_min_len(TREE_CHUNK * 4).map(|t| t.asleep).collect();
        let mut awake = vec![false; self.trees.len()];
        for (&island, &asleep) in islands.iter().zip(&asleep) {
            if !asleep && let Some(a) = awake.get_mut(island) {
                *a = true;
            }
        }
        // Every tree is visited (a reduction, not `any`, which would stop at the first woken).
        self.trees
            .par_iter_mut()
            .zip(&islands)
            .with_min_len(TREE_CHUNK * 4)
            .map(|(t, &island)| {
                let woken = t.asleep && awake.get(island).copied().unwrap_or(false);
                if woken {
                    t.asleep = false;
                    t.still_time = 0.0;
                }
                woken
            })
            .reduce(|| false, |a, b| a || b)
    }
}

/// The fastest a tree's joints and root turn, leaving out each leaf that spins on its own axis
/// (`kn-articulation`, `Link::spins_on_its_axis`) and that nothing touches: no contact, loop joint or rope reads
/// where it has turned to, so no row is linearised about a turn it makes (a pump's rotor, a drive shaft).
fn turning(t: &kn_articulation::Tree, read: &[bool]) -> f64 {
    if t.links.len() < 2 {
        // A lone body has no hinge of its own.
        return t.links.iter().map(|l| l.qd.length()).chain([t.root_w.length()]).fold(0.0, kn_math::det::max);
    }
    t.links
        .iter()
        .zip(t.leaves())
        .map(|(l, leaf)| {
            let unread = !read.get(l.body).copied().unwrap_or(true);
            if leaf && unread && l.spins_on_its_axis() { 0.0 } else { l.qd.length() }
        })
        .chain([t.root_w.length()])
        .fold(0.0, kn_math::det::max)
}
