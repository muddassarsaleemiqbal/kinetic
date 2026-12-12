//! One step: detect contacts, then substeps of dynamics, constraint solving and integration, then the readout,
//! breaking and sleeping.

use rayon::prelude::*;

use super::World;
use kn_articulation::{sleep, speed};
use kn_body::Place;
use kn_body::profile::phase;
use kn_math::DVec3;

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
        phase("merge", || self.merge_marked());
        // A world with nothing awake and nothing changed through its interface since its last step moves nothing in
        // this one: a sleeper wakes only when an awake body touches it, and every input from outside (a force, a
        // drive, a teleport) wakes its tree or counts as an edit. A settled pile of 10,000 boxes paid 0.65 ms a step
        // for its wake scans, a contact search, an empty solve and its write-back.
        let unchanged = self.planned.as_ref().is_some_and(|(_, e)| *e == self.edits);
        if unchanged && !self.trees.par_iter().with_min_len(TREE_CHUNK * 4).any(|t| !t.asleep && !t.links.is_empty()) {
            self.steps += 1;
            return;
        }
        // Contacts are found every `detect_steps` steps, with a speculative margin for that many steps' motion
        // (`detect.rs`), and sooner if the world was edited or a body left the bounds that margin gave it: until then
        // every pair that could touch has its points, whose separations each substep reads from the poses.
        let span = self.settings.detect_steps.max(1);
        let edited = self.planned.as_ref().is_none_or(|(_, e)| *e != self.edits);
        // A packed body that left its bounds was seen as the last step wrote it back (`lone_finish`); the general
        // trees' bodies are looked at here; and while anything sleeps, every body is read for the wake's checks. A
        // packed solver made afresh (a clone's) has no list of the general trees yet, so every body is read (round 13
        // review, finding 4: a clone mid-span missed a body the original saw leave).
        let sleepers = self.trees.par_iter().with_min_len(TREE_CHUNK * 4).any(|t| t.asleep);
        let every = sleepers || !self.lone.planned;
        let detect = self.since_detect + 1 >= span
            || edited
            || self.escape_pending
            || self.pushed_escaped()
            || phase("track", || if every { self.escaped() } else { self.general_escaped() });
        if detect {
            let pairs = phase("broad", || self.broad_phase());
            phase("narrow", || self.narrow_phase(&pairs));
            self.since_detect = 0;
            self.escape_pending = false;
        } else {
            self.since_detect += 1;
        }
        // Nothing asleep, nothing to wake: a settling pile is all awake until its islands fall asleep together.
        if sleepers {
            // A tree woken here has its contacts already: a sleeping body keeps its pairs with the ground and with
            // other sleepers (`kn-contact`, `Broad::pairs`), and the island it wakes with is joined through them.
            phase("wake", || {
                phase("wake.touched", || self.wake_touched());
                phase("wake.islands", || self.wake_islands());
            });
        }
        // Who slept as the last step was solved, against who is awake now: woken by the wake above or from outside
        // (a force, a drive, a new mass) since.
        if self.slept.iter().any(|&s| s) {
            let slept = core::mem::take(&mut self.slept);
            phase("wake.forget", || self.forget_walls(&slept));
            self.slept = slept;
        }
        // The lone bodies' constraints packed again when the contacts were found, the world edited or a tree's sleep
        // changed: else the last packing, its pairs and roles all as they were, holds.
        let asleep: Vec<bool> = self.trees.iter().map(|t| t.asleep).collect();
        let replan = detect
            || !self.lone.planned
            || self.planned.as_ref().is_none_or(|(was, e)| *was != asleep || *e != self.edits);
        phase("plan", || {
            if replan {
                phase("plan.lone", || self.scene().plan_lone());
            }
            phase("plan.gather", || self.scene().lone_gather());
        });
        if replan {
            self.planned = Some((asleep, self.edits));
        }
        phase("loops", || {
            phase("loops.clear", || self.scene().clear_rigid_loops());
            self.raise_loop_design();
        });
        self.substeps_now = self.substeps_needed();
        if kn_math::profile::ENABLED {
            self.profile_split();
        }
        self.scene().clear_rigid_impulses();
        phase("substeps", || {
            if self.scene().lone_alone() {
                let n = self.substeps_now;
                self.rescale_impulses(self.settings.substep_length(n).value());
                self.scene().lone_steps(n);
            } else {
                self.general_substeps();
            }
        });
        let h = self.settings.substep_length(self.substeps_now).value();
        // The sleep update once every `detect_steps` steps, over their time, on a count of its own: on the detection
        // span's, which every early search restarts, a world edited each step never slept, and the next update then
        // credited all the time since to whatever was there, a body just added too (round 13 review, finding 10).
        let sleeps = self.sleep_steps + 1 >= span;
        phase("finish", || self.finish_step(h, sleeps));
        self.since_sleep += self.settings.step.value();
        if sleeps {
            let dt = self.since_sleep;
            self.since_sleep = 0.0;
            self.sleep_steps = 0;
            phase("sleep", || self.update_sleep(dt));
        } else {
            self.sleep_steps += 1;
        }
        self.slept.clear();
        self.slept.extend(self.trees.iter().map(|t| t.asleep));
        // The applied forces were this step's.
        self.pushes.clear();
        self.steps += 1;
    }

    /// The step's substeps through the general solver. The loops' armature, set before the step from their weight
    /// shares ([`World::raise_loop_design`]), slows the links a loop's tension swings to what the set substeps
    /// resolve. The steps were once split finer within the step while the loops' measured tension swung a link
    /// faster than `MAX_TURN` a substep, and scene A ran 10 to 13 substeps a step for its slings and pinned rods; that
    /// tension also counted the slings' self-stress, which split a 4.6 t load's steps fourfold where the armature
    /// alone held it within 1 mJ.
    fn general_substeps(&mut self) {
        let n = self.substeps_now;
        let h = self.settings.substep_length(n).value();
        for done in 0..n {
            self.rescale_impulses(h);
            self.scene().substep_once(h, done == 0, done + 1 == n);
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
    fn finish_step(&mut self, h: f64, sleeps: bool) {
        phase("finish.store", || self.scene().lone_store());
        let (elapsed, step) = self.since_found();
        let left = phase("finish.lone", || {
            let (broad, bodies, every) = (&self.broad, &self.bodies, self.settings.detect_steps <= 1);
            let mut scene = kn_constraint::Scene {
                settings: self.settings,
                substeps_now: self.substeps_now,
                bodies,
                statics: &self.statics,
                trees: &mut self.trees,
                joints: &mut self.joints,
                couplings: &mut self.couplings,
                contacts: &mut self.contacts,
                ropes: &mut self.ropes,
                lone: &mut self.lone,
                faults: &mut self.faults,
                unsettled: &mut self.unsettled,
            };
            // Contacts found every step: nothing to look for.
            // Read at the step's end: the coming step's start.
            scene.lone_finish(sleeps, |b, (pose, v, w)| {
                !every
                    && bodies.get(b).is_none_or(|e| {
                        let now = kn_contact::Now {
                            pose: Some(pose),
                            v,
                            w,
                            reach: e.shape.local_half_extents().length(),
                            ..Default::default()
                        };
                        broad.escaped(b, e, &now, elapsed, step)
                    })
            })
        });
        self.escape_pending |= left;
        phase("finish.loads", || self.read_loads(h));
        // The riders' applied forces, which the welds' loads have read (`welded.rs`), were the step's.
        if self.has_riders {
            self.trees.par_iter_mut().with_min_len(super::readout::TREES_A_TASK).for_each(|t| {
                for r in t.links.iter_mut().flat_map(|l| l.riders.iter_mut()) {
                    r.force = DVec3::ZERO;
                    r.torque = DVec3::ZERO;
                }
            });
        }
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
            .filter(|t| !t.asleep && !t.links.is_empty())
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
            .filter(|t| !t.asleep && !t.links.is_empty())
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

    /// Each body, whether a contact, a loop joint or a rope reads its angle within the step. A contact on a round side
    /// whose centre of curvature is on the body's own hinge axis does not: a wheel's tyre on the ground meets it where
    /// the normal through its axle meets its rim, whatever its angle (`kn-constraint`, `View::separation`), so a
    /// spinning wheel need not split the step (spike W, `wheelspin-RESULTS.md`). Any other contact point (a flat face,
    /// an edge, a lug) does.
    fn read_bodies(&self) -> Vec<bool> {
        let mut read = vec![false; self.bodies.len()];
        let mut mark = |b: usize| {
            if let Some(slot) = read.get_mut(b) {
                *slot = true;
            }
        };
        for pair in self.contacts.pairs() {
            for p in self.contacts.points_of(pair) {
                if !self.round_on_axis(pair.a, p.round[0], p.centre_a) {
                    mark(pair.a);
                }
                if !self.round_on_axis(pair.b, p.round[1], p.centre_b) {
                    mark(pair.b);
                }
            }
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

    /// Whether a contact point on `body`, of radius of curvature `round` about `centre` (the body's coordinates), is
    /// round about the axis of the hinge the body turns on: its centre on that axis, to rounding. For a lone free
    /// body, on its axis of symmetry (`Link::on_symmetry_axis`; #81).
    fn round_on_axis(&self, body: usize, round: f64, centre: DVec3) -> bool {
        let Some(b) = self.bodies.get(body) else { return false };
        let Place::Link { tree, link } = b.place else { return false };
        if round <= 0.0 {
            return false;
        }
        // A rider's centre in its composite link's frame, where the link's joint is given.
        let centre = b.rider.map_or(centre, |r| r.offset.transform_point(centre));
        let Some(t) = self.trees.get(tree) else { return false };
        if let [lone] = t.links.as_slice()
            && lone.parent == kn_articulation::Parent::Free
        {
            return lone.on_symmetry_axis(centre);
        }
        let Some((_, d)) = t.links.get(link).and_then(|l| l.joint) else {
            return false;
        };
        if !matches!(d.kind, kn_articulation::JointKind::Hinge { .. }) {
            return false;
        }
        let axis = d.frame_child * DVec3::X;
        let r = centre - d.anchor_child;
        (r - axis * r.dot(axis)).length() <= 1e-9 * kn_math::det::max(r.length(), 1.0)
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
    fn update_sleep(&mut self, dt: f64) {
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

    /// Drops the kept impulses of every contact between a tree woken since the last step was solved and one that was
    /// awake then (`asleep`: each tree's sleep at the last step's end; a tree added since has kept nothing). Woken from
    /// outside before the step (`World::apply_force`, a drive, a new mass), a tree read as awake to a snapshot taken at
    /// the step's start, and a light box under a plank kept the plank's weight as its warm start and left at 26 m/s
    /// (the round 11 review, finding 1). The awake side was solved against the sleeping one as against a wall
    /// (`Side::Still`): a pair met slower than any wake has no impulse yet and joins no island, so a heavy body that
    /// came to rest on a sleeping light one built its weight and friction against an immovable side. That is no warm
    /// start once both move: a fuzzed pile's 1.6 g foam box, woken under a body with 5.6 kN of friction kept against
    /// it, left at 1,838 m/s. A sleeper's contacts with the ground and with other sleepers were solved with both sides
    /// as they were, and keep theirs.
    fn forget_walls(&mut self, asleep: &[bool]) {
        let was = |t: Option<usize>| t.and_then(|t| asleep.get(t).copied());
        let now = |t: Option<usize>| t.and_then(|t| self.trees.get(t)).is_some_and(|t| !t.asleep);
        let walls: Vec<(usize, usize)> = self
            .contacts
            .pairs()
            .iter()
            .filter(|pair| {
                let (ta, tb) = (self.now(pair.a).tree, self.now(pair.b).tree);
                let woken = |t: Option<usize>| was(t) == Some(true) && now(t);
                let awake = |t: Option<usize>| was(t) == Some(false);
                (woken(ta) && awake(tb)) || (woken(tb) && awake(ta))
            })
            .map(|pair| (pair.start(), self.contacts.points_of(pair).len()))
            .collect();
        for (start, n) in walls {
            for p in self.contacts.points_mut().iter_mut().skip(start).take(n) {
                p.lambda_n = 0.0;
                p.lambda_t = [0.0; 2];
            }
        }
    }

    /// Drops the kept impulses of every contact between one of `sleepers` (sorted or not; bodies of a tree that slept
    /// as the last step was solved) and a body whose tree was awake then: they were solved against the sleeper as
    /// against a wall (see [`World::forget_walls`]).
    pub(crate) fn forget_walls_of(&mut self, sleepers: &[usize]) {
        let mut sleepers = sleepers.to_vec();
        sleepers.sort_unstable();
        let asleep = |b: usize| sleepers.binary_search(&b).is_ok();
        let awake_then = |b: usize| self.tree_of(b).and_then(|t| self.slept.get(t)) == Some(&false);
        let walls: Vec<(usize, usize)> = self
            .contacts
            .pairs()
            .iter()
            .filter(|p| (asleep(p.a) && awake_then(p.b)) || (asleep(p.b) && awake_then(p.a)))
            .map(|pair| (pair.start(), self.contacts.points_of(pair).len()))
            .collect();
        for (start, n) in walls {
            for p in self.contacts.points_mut().iter_mut().skip(start).take(n) {
                p.lambda_n = 0.0;
                p.lambda_t = [0.0; 2];
            }
        }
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
/// where it has turned to, so no row is linearised about a turn it makes (a pump's rotor, a drive shaft). A rotor
/// hinged straight to the world is such a leaf, its tree's only link (#81). A lone free body that nothing reads
/// turns, for this, only as fast as its axis of symmetry does (`Link::free_turn`): a spinning wheel thrown clear.
fn turning(t: &kn_articulation::Tree, read: &[bool]) -> f64 {
    // A composite link is read if any of its riders is (round 13 review, risk 12: a contact on a rider other than the
    // first went unseen, and a spinning hub's welded cube met a block in one long step).
    let unread = |l: &kn_articulation::Link| {
        let body_unread = |b: usize| !read.get(b).copied().unwrap_or(true);
        if l.riders.is_empty() { body_unread(l.body) } else { l.riders.iter().all(|r| body_unread(r.body)) }
    };
    if let [lone] = t.links.as_slice()
        && lone.parent == kn_articulation::Parent::Free
    {
        return if unread(lone) { lone.free_turn(t.root_w).0 } else { t.root_w.length() };
    }
    t.links
        .iter()
        .zip(t.leaves())
        .map(|(l, leaf)| if leaf && unread(l) && l.spins_on_its_axis() { 0.0 } else { l.qd.length() })
        .chain([t.root_w.length()])
        .fold(0.0, kn_math::det::max)
}
