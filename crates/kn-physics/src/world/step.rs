//! One step: detect contacts, then substeps of dynamics, constraint solving and integration, then the readout,
//! breaking and sleeping.

use rayon::prelude::*;

use super::World;
use super::machine::Taken;
use kn_body::Place;
use kn_body::profile::phase;
use kn_constraint::at_home;
use kn_math::DVec3;

/// The most a joint may turn in one substep, in radians.
const MAX_TURN: f64 = kn_articulation::MAX_TURN;
/// The most a body of a loose heap may turn while its contacts' rows hold, in radians ([`World::step_heaps`]).
const HEAP_TURN: f64 = 0.5;
/// The most a step's substeps are multiplied by.
pub(super) const MAX_SPLIT: usize = 16;
/// Trees per task on the thread pool, for the passes over every tree that read or set a few flags and speeds: a
/// task of fewer cost more to hand over than to run (scene A's 607 trees were three tasks a pass, some ten passes a
/// step; spike `achain`).
const TREE_CHUNK: usize = 1024;

/// Which awake trees are asked about: the loose heaps', solved on substeps of their own (`kn-constraint`, `lone/single.rs`), the others, or all, where a solver takes
/// them all alike.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Whose<'a> {
    Heaps,
    Rest,
    All,
    /// These trees' alone, in order: the others are known to split no step.
    Among(&'a [usize]),
}

impl World {
    pub(crate) fn step_once(&mut self) {
        if self.advance(None) {
            self.finish();
        }
    }

    /// Whether a drive on `joint` can be set after this step's contacts are found without changing any body's sleep:
    /// both its bodies are awake (or static).
    #[must_use]
    pub fn drive_awake(&self, joint: super::JointId) -> bool {
        self.joints.get(self.joint_at(joint)).is_some_and(|j| {
            [j.parent, j.child]
                .into_iter()
                .all(|b| self.tree_of(b).and_then(|t| self.trees.get(t)).is_none_or(|t| !t.asleep))
        })
    }

    /// One step coupled to a network, on the world's pool (the `aframe` spike, decisions §38): `solve` the network
    /// (beside the contact search, when `awake` says every drive's bodies are awake and the search is certain to run
    /// this step), `apply` its drives, step, `settle` the network on the motion, and `commit` it beside the step's
    /// readout and sleep. The search looks as far as the drives before took their bodies; where the new ones, or what was
    /// applied beside them, take a body further from the path it was searched along than the search's margin allows for,
    /// or changed what may touch what, the contacts are searched again ([`World::advance`]). The settlement reads only
    /// joint positions, which the readout and sleep leave (where a joint could break in the readout, it waits for it).
    pub fn step_coupled<T: Send>(
        &mut self,
        awake: bool,
        solve: impl FnOnce() -> T + Send,
        apply: impl FnOnce(&mut Self, &mut T) + Send,
        settle: impl FnOnce(&Self, &mut T) + Send,
        commit: impl FnOnce(T) + Send,
    ) {
        super::pool::run(self.load(), || {
            // No merge, no quiet mass change to check, a search every step, and something awake: the step searches.
            let early = awake
                && self.unmerged.is_empty()
                && self.reloads.is_empty()
                && self.settings.detect_steps <= 1
                && self.trees.iter().any(|t| !t.asleep && !t.links.is_empty());
            let mut result = if early { rayon::join(solve, || self.detect_contacts()).0 } else { solve() };
            let searched = early.then(|| self.touching());
            apply(self, &mut result);
            let advanced = self.advance(searched);
            if advanced && self.deferred_breaks.is_empty() && self.joints.iter().all(|j| j.desc.member.is_none()) {
                settle(self, &mut result);
                rayon::join(|| commit(result), || self.finish());
            } else {
                if advanced {
                    self.finish();
                }
                settle(self, &mut result);
                commit(result);
            }
        });
    }

    /// This step's contact search: the scheduled one when contacts are found every step, else a full search whose
    /// pairs, if all keep their manifolds, are turned without colliding them again (`kn-contact`, `refresh_kept`).
    pub(super) fn detect_contacts(&mut self) {
        if self.settings.detect_steps.max(1) == 1 {
            self.detect_active();
        } else {
            let pairs = phase("broad", || self.broad_phase());
            phase("narrow", || {
                let dt = kn_units::Seconds::new(self.span());
                let kept = !self.active.full
                    && kn_contact::refresh_kept(&mut self.contacts, &pairs, &self.now, &self.bodies, dt);
                if kept {
                    self.active.scheduled += 1;
                } else {
                    self.narrow_phase(&pairs);
                }
            });
        }
    }

    /// The step up to its substeps' end; `false` if nothing moved. Its contacts may have been `searched` already, when the
    /// world's edits stood there ([`World::touching`]): before the forces and drives of the step were known.
    fn advance(&mut self, searched: Option<u64>) -> bool {
        self.release_locks();
        self.follow_ball_stops();
        phase("merge", || self.merge_marked());
        phase("reload", || self.reload_step(self.settings.detect_steps.max(1)));
        phase("roster", || {
            let structure = self.structure();
            self.lone.roster.keep_or_call(structure, &self.joints, &self.externals, &self.bodies);
            self.lone.roster.unridden = !self.has_riders;
        });
        // A world with nothing awake and nothing changed through its interface since its last step moves nothing in
        // this one: a sleeper wakes only when an awake body touches it, and every input from outside (a force, a
        // drive, a teleport) wakes its tree or counts as an edit. A settled pile of 10,000 boxes paid 0.65 ms a step
        // for its wake scans, a contact search, an empty solve and its write-back. It stands still only once a
        // search has found its last sleepers' pairs where they sleep, as a search does in a world where something
        // else is still awake: else whether a world's sleepers kept the normals of the pose they were last searched
        // at depended on whether the rest of their world slept too, and two worlds stepped apart, then joined,
        // differed from one that held both (`tests/absorb.rs`).
        // Nor does a machine alone in its world, nothing on which may touch the rest of it, look for contacts.
        let apart = phase("apart", || self.all_apart());
        if !apart {
            phase("kicks", || self.find_kicks());
        }
        let unchanged = self.planned.as_ref().is_some_and(|(_, e, _)| *e == self.edits) && !self.sleep_unsearched;
        if unchanged && !self.trees.par_iter().with_min_len(TREE_CHUNK).any(|t| !t.asleep && !t.links.is_empty()) {
            self.steps += 1;
            self.asked.forget();
            self.lone.roster.over();
            return false;
        }
        // Contacts are found every `detect_steps` steps, with a speculative margin for that many steps' motion
        // (`detect.rs`), and sooner if the world was structurally edited or a body left the bounds that margin gave it:
        // until then every pair that could touch has its points, whose separations each substep reads from the poses.
        // Pure mass changes (`set_mass`) move no poses or bounds and keep the existing contact set.
        let span = self.settings.detect_steps.max(1);
        let structure = self.structure();
        let edited = self.planned.as_ref().is_none_or(|(_, _, s)| *s != structure);
        // A packed body that left its bounds was seen as the last step wrote it back (`lone_finish`); the general
        // trees' bodies are looked at here; and while anything sleeps, every body is read for the wake's checks. A
        // packed solver made afresh (a clone's) has no list of the general trees yet, so every body is read (round 13
        // review, finding 4: a clone mid-span missed a body the original saw leave).
        let sleepers = self.trees.par_iter().with_min_len(TREE_CHUNK).any(|t| t.asleep);
        let every = sleepers || !self.lone.planned;
        let detect = self.since_detect + 1 >= span
            || edited
            || self.escape_pending
            || self.pushed_escaped(self.since_found())
            || phase("track", || if every { self.escaped() } else { self.general_escaped() });
        if detect {
            let holds = searched == Some(self.touching())
                && !phase("track", || self.pushed_escaped((0.0, self.settings.step.value())));
            if !holds && !apart {
                self.detect_contacts();
            }
            self.since_detect = 0;
            self.escape_pending = false;
            self.sleep_unsearched = false;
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
                // After the islands, so a tree woken quietly does not wake its own.
                phase("wake.quiet", || self.wake_quiet());
            });
        }
        // A blow that could break a member: the step can be taken again without it (`struck.rs`).
        self.before = phase("struck", || self.blow_foreseen().then(|| Box::new(self.clone())));
        self.solve_step(detect);
        true
    }

    /// The step's solve, its contacts found and its sleepers woken: afresh if `detect` says the contacts are new.
    pub(super) fn solve_step(&mut self, detect: bool) {
        // The ropes' own weight on the bodies awake now, read before the lone bodies are gathered.
        phase("ropes.weight", || self.hang_rope_weights());
        if phase("machine", || self.machine_step()) == Taken::Whole {
            return;
        }
        // Who slept as the last step was solved, against who is awake now: woken by the wake above or from outside
        // (a force, a drive, a new mass) since.
        // Only a tree asleep then and awake now has walls to forget.
        if self.slept.iter().zip(&self.trees).any(|(&was, t)| was && !t.asleep) {
            let slept = core::mem::take(&mut self.slept);
            phase("wake.forget", || self.forget_walls(&slept));
            self.slept = slept;
        }
        // The lone bodies' constraints packed again when the contacts were found, the world edited or a tree's sleep
        // changed: else the last packing, its pairs and roles all as they were, holds.
        let asleep = self.sleepers();
        let structure = self.structure();
        let replan = detect
            || !self.lone.planned
            || self.planned.as_ref().is_none_or(|(was, _, s)| *was != asleep || *s != structure);
        phase("plan", || {
            if replan {
                phase("plan.lone", || self.scene().plan_lone());
            }
            phase("plan.gather", || self.scene().lone_gather());
        });
        if replan {
            self.planned = Some((asleep, self.edits, structure));
        } else if let Some((_, e, _)) = &mut self.planned {
            *e = self.edits;
        }
        phase("loops", || {
            phase("loops.clear", || self.scene().clear_rigid_loops());
            self.raise_loop_design();
        });
        let (turned, refind) = phase("turns", || self.substeps_needed(Whose::Rest));
        let base = self.settings.substeps.max(1);
        // A body pressed far above its weight splits the step too, its contacts stiffer with it (`loaded.rs`).
        let loads = phase("loads", || self.load_splits(MAX_SPLIT));
        phase("heaps", || self.step_heaps(&loads));
        let k = self.most_loaded(&loads, false);
        let scale = f64::from(u32::try_from(k).unwrap_or(1));
        // What a per-island split would be worth here, for §1568: every tree's own need against the world's one
        // number, which is the largest of them. Counted only under the profile.
        if kn_math::profile::ENABLED {
            let own: usize = loads.iter().sum();
            kn_math::profile::count("split: substeps if each tree had its own", u64::try_from(own).unwrap_or(0));
            kn_math::profile::count(
                "split: substeps as one world",
                u64::try_from(loads.len().saturating_mul(k)).unwrap_or(0),
            );
        }
        self.substeps_now = turned.max(base * k);
        self.contact_scale = scale;
        if kn_math::profile::ENABLED {
            self.profile_split();
        }
        self.scene().clear_rigid_impulses();
        self.by_ends.clear();
        phase("substeps", || {
            if self.scene().lone_alone() {
                let n = self.substeps_now;
                if let Some(set) = phase("fast", || self.fast_set(&loads)) {
                    // Only the fast or pressed bodies and the neighbours they could fling take the finer substeps
                    // (`kn-constraint`, `lone/multirate.rs`); the rest of the world steps once.
                    (self.substeps_now, self.contact_scale) = (base, 1.0);
                    self.rescale_impulses(self.settings.substep_length(base).value());
                    self.scene().lone_multirate(&set, n, scale);
                    return;
                }
                self.rescale_impulses(self.settings.substep_length(n).value());
                self.scene().lone_steps(n);
            } else {
                self.general_substeps(refind);
                self.by_ends.extend_from_slice(&self.lone.end_trees);
            }
        });
    }

    /// Whether tree `t` is one of `whose`.
    pub(super) fn is_whose(&self, whose: Whose<'_>, t: usize) -> bool {
        match whose {
            Whose::All => true,
            Whose::Heaps => self.lone.is_heaped(t),
            Whose::Rest => !self.lone.is_heaped(t),
            Whose::Among(some) => some.binary_search(&t).is_ok(),
        }
    }

    /// The largest of the trees' splits for their contacts' loads ([`World::load_splits`]): of those in loose heaps, or of the others.
    fn most_loaded(&self, loads: &[usize], heaped: bool) -> usize {
        let of = |(t, _): &(usize, &usize)| self.lone.is_heaped(*t) == heaped;
        if !self.lone.any_heaps() {
            return if heaped { 1 } else { loads.iter().copied().fold(1, usize::max) };
        }
        loads.iter().enumerate().filter(of).map(|(_, &k)| k).fold(1, usize::max)
    }

    /// The loose heaps' step, in single precision and small substeps of their own whatever the rest of the world takes (`kn-constraint`, `lone/single.rs`, §1610):
    /// [`kn_constraint::RATE`] a second or more, with contacts of [`kn_constraint::HERTZ`] or stiffer.
    ///
    /// The rows are made once a round. A gap follows its bodies' turns exactly and only its lever's direction is the round's start's, so in a round a body may
    /// turn [`HEAP_TURN`], and in a substep [`MAX_TURN`], what an impact would turn it by counted too. A load that would split the step to
    /// stiffen its contacts (`loaded.rs`) finds them stiffer already, and only more than that splits it further.
    fn step_heaps(&mut self, loads: &[usize]) {
        if !self.lone.any_heaps() {
            return;
        }
        let (count, step) = (|n: usize| f64::from(u32::try_from(n).unwrap_or(u32::MAX)), self.settings.step.value());
        let whole = |x: f64| (1..=MAX_SPLIT * 4).find(|&n| count(n) >= x * (1.0 - 1e-9)).unwrap_or(MAX_SPLIT * 4);
        let awake = self.trees.iter().enumerate().filter(|(t, _)| self.lone.is_heaped(*t));
        let own = awake.map(|(_, t)| t.root_w.length()).fold(0.0, kn_math::det::max);
        let struck = kn_math::det::max(own, self.impact_turn(MAX_TURN * kn_constraint::RATE, Whose::Heaps));
        let stiffer = kn_math::det::max(1.0, kn_constraint::HERTZ / self.settings.contact_hertz);
        let pressed = kn_math::det::max(1.0, count(self.most_loaded(loads, true)) / stiffer);
        let least = kn_math::det::max(kn_constraint::RATE * step, count(self.settings.substeps.max(1)));
        let rounds = whole(own * step / HEAP_TURN);
        let all = kn_math::det::max(least * pressed, struck * step / MAX_TURN);
        let each = whole(all / count(rounds));
        // The points' impulses are a substep's of the last step's length, which the rest of the world's solve scales to its own.
        if self.impulse_step <= 0.0 {
            self.impulse_step = step;
        }
        let kept = self.impulse_step;
        let hertz = self.settings.contact_hertz * stiffer * pressed;
        self.scene().lone_heaps((rounds, each), hertz, kept);
    }

    /// The step's end: what the solve left read back, the step taken again where a blow broke a member in it
    /// (`struck.rs`), the breaks and the sleep.
    fn finish(&mut self) {
        // The sleep update once every `detect_steps` steps, over their time, on a count of its own: on the detection
        // span's, which every early search restarts, a world edited each step never slept, and the next update then
        // credited all the time since to whatever was there, a body just added too (round 13 review, finding 10).
        let sleeps = self.sleep_steps + 1 >= self.settings.detect_steps.max(1);
        let before = self.before.take();
        phase("finish", || self.read_back(sleeps));
        let judged = before.is_some_and(|before| self.take_again(*before, sleeps));
        if !judged {
            phase("finish", || self.judge_members());
        }
        // The ropes' mass nodes split in and merged out for the next step, before the sleep update reads the trees.
        phase("ropes.nodes", || self.update_rope_nodes());
        if self.cargo.is_some() {
            phase("cargo", || self.cargo_step());
        }
        self.since_sleep += self.settings.step.value();
        if sleeps {
            let dt = self.since_sleep;
            self.since_sleep = 0.0;
            self.sleep_steps = 0;
            phase("sleep", || self.update_sleep(dt));
            // Asleep now and not as the step began: its pairs were last searched before this step's motion.
            let fell = |(i, t): (usize, &kn_articulation::Tree)| {
                t.asleep && self.slept.get(i) != Some(&true) && !t.links.is_empty()
            };
            let trees = self.trees.par_iter().enumerate().with_min_len(self.trees_a_task(TREE_CHUNK));
            self.sleep_unsearched |= trees.any(fell);
        } else {
            self.sleep_steps += 1;
        }
        self.slept = self.sleepers();
        // The applied forces were this step's.
        self.pushes.clear();
        self.kicks.clear();
        self.lone.roster.over();
        self.steps += 1;
        self.asked.forget();
    }

    /// The step's substeps through the general solver. The loops' armature, set before the step from their weight
    /// shares ([`World::raise_loop_design`]), slows the links a loop's tension swings to what the set substeps
    /// resolve. The steps were once split finer within the step while the loops' measured tension swung a link
    /// faster than `MAX_TURN` a substep, and scene A ran 10 to 13 substeps a step for its slings and pinned rods; that
    /// tension also counted the slings' self-stress, which split a 4.6 t load's steps fourfold where the armature
    /// alone held it within 1 mJ.
    ///
    /// With `refind`, every substep after the first finds the contacts again at its start. The general solver holds
    /// each point's normal fixed in the world through the step (`kn-constraint`, `rows.rs`), and a part that turns
    /// further than [`MAX_TURN`] in the step carries its own side of the contact round with it: a box rod spun at
    /// 40 rad/s on a hinge at 60 Hz × 4 was found 0.67 rad short of a thin plate, its point under the plate's corner a
    /// fifth nearer the hinge than where the corner meets it, and it turned the whole step into the plate, then
    /// through it, where 240 Hz stops it on the plate's face (#105).
    ///
    /// A blow, or a load at a lever on a part of nearly no inertia, can set a joint turning within the step as fast as nothing did at its start:
    /// what is left of the step is then split finer, by twos, up to the most a step is split. A 58 mg rod in a chain whose foot struck the
    /// ground, 80 rad/s as the step began, went to 50,000 through its eight substeps and threw 1.6 kg at 30 m/s (#43).
    fn general_substeps(&mut self, mut refind: bool) {
        let most = self.settings.substeps.max(1) * MAX_SPLIT;
        let mut left = self.substeps_now;
        let mut first = true;
        while left > 0 {
            let h = self.settings.substep_length(self.substeps_now).value();
            self.rescale_impulses(h);
            let again = refind && !first;
            if again {
                phase("refind", || self.detect_contacts());
            }
            self.scene().substep_once(h, first || again, left == 1);
            (left, first) = (left - 1, false);
            let mut turn =
                if left > 0 && 2 * self.substeps_now <= most { self.fastest_turn(Whose::Rest) * h } else { 0.0 };
            while turn > MAX_TURN && 2 * self.substeps_now <= most {
                (self.substeps_now, left, refind, turn) = (2 * self.substeps_now, 2 * left, true, 0.5 * turn);
            }
        }
    }

    /// The fastest anything awake turns that a row reads the angle of.
    pub(super) fn fastest_turn(&self, whose: Whose<'_>) -> f64 {
        let grain = self.trees_a_task(TREE_CHUNK);
        let awake = || {
            let trees = self.trees.par_iter().enumerate().with_min_len(grain);
            trees.filter(|(i, t)| !t.asleep && !t.links.is_empty() && self.is_whose(whose, *i)).map(|(_, t)| t)
        };
        let rate = |t: &kn_articulation::Tree| {
            t.links.iter().map(|l| l.qd.length()).chain([t.root_w.length()]).fold(0.0, kn_math::det::max)
        };
        let plain = awake().map(rate).reduce(|| 0.0, kn_math::det::max);
        let h = self.settings.substep_length(self.substeps_now).value();
        // Only then is it asked which are shafts that spin on their own axes: nothing reads those.
        if plain * h <= MAX_TURN {
            return plain;
        }
        self.fastest_read(MAX_TURN / h, whose)
    }

    /// Scales the kept contact, limit and coupling impulses, which warm-start the next substep, from the substep
    /// length they were solved at to `h`'s: an impulse is a force times its substep, so a contact's impulse from a
    /// substep of 1/240 s carried into one of 1/480 s pushed with twice its force. The substep count changes from
    /// step to step with the joints' rates. A loop joint's linear
    /// impulses keep their own length (`lambda_step`) and are left alone.
    ///
    /// Only what the substep before it carried too is scaled up. A blow's impulse is the momentum it stopped, whatever the substep's length: a chain's last
    /// bend, stopped in the last of 32 substeps, went into the next step's first of 4 as a force, with eight times the impulse that had stopped it, and 27 J of
    /// chain left at 1.2 kJ (#43, decisions §1100).
    pub(super) fn rescale_impulses(&mut self, h: f64) {
        let old = self.impulse_step;
        self.impulse_step = h;
        if old <= 0.0 || old == h {
            return;
        }
        let ratio = h / old;
        // An impulse's scale by the share of it that persisted.
        let scale = |steady: f64| if ratio > 1.0 { 1.0 + (ratio - 1.0) * steady } else { ratio };
        let turn = |p: &mut kn_contact::ContactPoint| {
            let by = scale(1.0 - p.blow);
            p.lambda_n *= by;
            p.lambda_t = p.lambda_t.map(|t| t * by);
        };
        // In a part of a step, that part's alone (`machine/parted.rs`).
        if self.sitting.is_some() {
            let out: Vec<bool> = self.contacts.pairs().iter().map(|p| self.sits(p.a) || self.sits(p.b)).collect();
            let runs = self.contacts.runs_mut().into_iter().zip(out).filter(|(_, out)| !out);
            runs.for_each(|((_, run), _)| run.iter_mut().for_each(turn));
        } else {
            self.contacts.points_mut().iter_mut().for_each(turn);
        }
        let out: Vec<bool> = match self.sitting {
            Some(_) => self.joints.iter().map(|j| self.sits(j.parent) || self.sits(j.child)).collect(),
            None => Vec::new(),
        };
        let sits = |j: usize| out.get(j).copied().unwrap_or(false);
        for (_, j) in self.joints.iter_mut().enumerate().filter(|(i, _)| !sits(*i)) {
            // Each with the force before it (`kn-constraint`, `store_impulse`).
            for (l, &before) in j.lambda.iter_mut().zip(&j.before).skip(3) {
                *l *= scale(kn_constraint::persisted(*l * before * old, *l * *l));
            }
        }
        for c in self.couplings.iter_mut().filter(|c| !c.terms.iter().any(|t| sits(t.0))) {
            c.lambda *= ratio;
            if let Some(compliant) = c.compliant.as_deref_mut() {
                compliant.lambda.iter_mut().for_each(|l| *l *= ratio);
            }
        }
    }

    /// What the step's solve left, read back into the bodies and joints, `sleeps` where the sleep update follows.
    pub(super) fn read_back(&mut self, sleeps: bool) {
        if self.on_machine_solver() {
            self.machine_finish();
        } else {
            self.read_step(self.settings.substep_length(self.substeps_now).value(), sleeps);
            if self.sitting.is_some() {
                phase("finish.machines", || {
                    self.take_in();
                    self.machine_finish();
                });
            }
        }
    }

    /// The members past their strength broken, and the solvers' lists made again if any was.
    pub(super) fn judge_members(&mut self) {
        let was = self.structure();
        self.break_members();
        if self.structure() != was {
            self.lone.roster.forget();
            self.scene().call_roster();
        }
    }

    /// The step's end: the lone bodies' impulses and states kept and every tree's applied forces cleared (in one
    /// pass over the trees, `lone_finish`), the joints' loads read and the general trees' velocities synchronised.
    fn read_step(&mut self, h: f64, sleeps: bool) {
        phase("finish.store", || self.scene().lone_store());
        let (elapsed, step) = self.since_found();
        let left = phase("finish.lone", || {
            let (broad, bodies, every) = (&self.broad, &self.bodies, self.settings.detect_steps <= 1);
            let mut scene = kn_constraint::Scene {
                settings: self.settings,
                substeps_now: self.substeps_now,
                contact_scale: self.contact_scale,
                bodies,
                statics: &self.statics,
                trees: &mut self.trees,
                joints: &mut self.joints,
                couplings: &mut self.couplings,
                externals: &mut self.externals,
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
        phase("finish.anchors", || self.update_anchors());
        phase("finish.loads", || self.read_loads(h));
        self.rub_bearings();
        // The riders' applied forces, which the welds' loads have read (`welded.rs`), were the step's.
        if self.has_riders {
            self.trees.par_iter_mut().with_min_len(TREE_CHUNK).for_each(|t| {
                for r in t.links.iter_mut().flat_map(|l| l.riders.iter_mut()) {
                    r.force = DVec3::ZERO;
                    r.torque = DVec3::ZERO;
                }
            });
        }
        // Each general tree's velocities from its own state alone: side by side.
        let statics = &self.statics;
        let trees = super::readout::general_awake(&mut self.trees, &self.lone.general_trees);
        at_home(trees, |t| t.sync_velocities(statics));
        // Loop welds' shares by their frames' stiffness (#144), before the members are judged.
        self.share_loops();
    }

    /// The settings' substeps, or more so that no joint or free body turns more than [`MAX_TURN`] in a
    /// substep: the contacts and joint rows are solved at the substep's start configuration, which is only valid
    /// while it changes little (a whipping chain's tip turns at thousands of rad/s), and the free motion's
    /// Runge-Kutta step turns a body with an error of about `(ω h)⁵ / 120`, under 1e-6 at that turn. At most
    /// [`MAX_SPLIT`] times the settings' count.
    ///
    /// A shaft spinning on its own axis that nothing touches is left out (see [`turning`]): scene A's two pump
    /// rotors, 150 rad/s on their hinges, split every step of the whole machine three ways.
    ///
    /// A body that strikes something within the step counts as turning as fast as the impact would turn it
    /// ([`World::impact_turn`]): it starts the step slow and leaves the impact fast.
    ///
    /// Also whether the step turns something further than [`MAX_TURN`], which finds its contacts again at each later
    /// substep ([`World::general_substeps`]).
    ///
    /// Only `whose` bodies count: the loose heaps take substeps of their own ([`World::step_heaps`]).
    pub(super) fn substeps_needed(&self, whose: Whose<'_>) -> (usize, bool) {
        let base = self.settings.substeps.max(1);
        let rate = |t: &kn_articulation::Tree| {
            if t.asleep || t.links.is_empty() {
                return 0.0;
            }
            t.links.iter().map(|l| l.qd.length()).chain([t.root_w.length()]).fold(0.0, kn_math::det::max)
        };
        let most = kn_math::det::max;
        let plain = if let Whose::Among(some) = whose {
            let some = some.par_iter().with_min_len(TREE_CHUNK).filter_map(|&t| self.trees.get(t));
            some.map(rate).reduce(|| 0.0, most)
        } else {
            let all = self.trees.par_iter().enumerate().with_min_len(self.trees_a_task(TREE_CHUNK));
            all.filter(|(i, _)| self.is_whose(whose, *i)).map(|(_, t)| rate(t)).reduce(|| 0.0, most)
        };
        // A body that strikes something in the step may leave the impact turning as it did not at the step's start.
        let step = self.settings.step.value();
        let impact = self.impact_turn(MAX_TURN / step, whose);
        let plain = kn_math::det::max(plain, impact);
        if self.substeps_for(plain) == base && plain * step <= MAX_TURN {
            return (base, false);
        }
        // Something turns fast enough to split the step or to outrun its contacts: unless it is a shaft spinning on
        // its own axis that nothing touches. Found only then, so a pile of 80,000 boxes pays nothing for it.
        let fastest = kn_math::det::max(self.fastest_read(MAX_TURN / step, whose), impact);
        let split = if self.substeps_for(plain) == base { base } else { self.substeps_for(fastest) };
        (split, fastest * step > MAX_TURN)
    }

    /// The awake trees something of which turns faster than `limit` (rad/s), whether or not anything reads its angle, in
    /// order: a slower one splits no step. Of `whose` trees.
    fn turning_over(&self, limit: f64, whose: Whose<'_>) -> Vec<usize> {
        let over = |t: &kn_articulation::Tree| {
            let turns = || t.links.iter().map(|l| l.qd.length()).chain([t.root_w.length()]).any(|w| w > limit);
            !t.asleep && !t.links.is_empty() && turns()
        };
        if let Whose::Among(some) = whose {
            let some = some.par_iter().with_min_len(TREE_CHUNK).copied();
            return some.filter(|&i| self.trees.get(i).is_some_and(over)).collect();
        }
        let all = self.trees.par_iter().enumerate().with_min_len(self.trees_a_task(TREE_CHUNK));
        all.filter(|(i, t)| over(t) && self.is_whose(whose, *i)).map(|(i, _)| i).collect()
    }

    /// The fastest anything awake turns that a row reads the angle of, of what turns faster than `limit` (rad/s); else 0.
    fn fastest_read(&self, limit: f64, whose: Whose<'_>) -> f64 {
        let turns = self.turning_over(limit, whose);
        let read = self.read_among(&turns);
        let turns = turns.par_iter().with_min_len(self.trees_a_task(TREE_CHUNK)).filter_map(|&t| self.trees.get(t));
        turns.map(|t| turning(t, &read)).reduce(|| 0.0, kn_math::det::max)
    }

    /// [`World::read_bodies`] where one of `trees` is asked about; nothing is read where none is, so a pile whose every
    /// body turns slowly pays for no pass over its contacts.
    fn read_among(&self, trees: &[usize]) -> Vec<bool> {
        if trees.is_empty() { Vec::new() } else { self.read_bodies() }
    }

    /// When the step is split, the packed solver's fast bodies and their neighbours, if they can take the finer
    /// substeps alone ([`kn_constraint::Scene::lone_fast_set`]): the awake trees that would split it themselves, by
    /// their turn or by their contacts' `loads` ([`World::load_splits`]).
    fn fast_set(&mut self, loads: &[usize]) -> Option<kn_constraint::FastSet> {
        let base = self.settings.substeps.max(1);
        if self.substeps_now <= base {
            return None;
        }
        let limit = MAX_TURN / self.settings.step.value();
        let turns = self.turning_over(limit, Whose::Rest);
        let read = self.read_among(&turns);
        let mut turns = turns
            .into_iter()
            .filter(|&t| self.trees.get(t).is_some_and(|tree| self.substeps_for(turning(tree, &read)) > base));
        let mut next = turns.next();
        let fast: Vec<usize> = self
            .trees
            .iter()
            .enumerate()
            .filter(|(i, t)| {
                let turns_fast = next == Some(*i);
                if turns_fast {
                    next = turns.next();
                }
                !t.asleep
                    && !t.links.is_empty()
                    && self.is_whose(Whose::Rest, *i)
                    && (turns_fast || loads.get(*i).is_some_and(|&k| k > 1))
            })
            .map(|(i, _)| i)
            .collect();
        self.scene().lone_fast_set(&fast)
    }

    /// Hands the step's substeps to the profile, and when the step was split, the tree that split it.
    fn profile_split(&self) {
        kn_math::profile::count("world: steps", 1);
        // How much of its strength the worst member of each tree is using, for the welded-fragments design: a
        // clump may only go to a fast path while every member it holds is far from breaking.
        let mut worst = vec![0.0_f64; self.trees.len()];
        for j in self.joints.iter().filter(|j| j.place != kn_articulation::JointPlace::Broken) {
            let Some(s) = j.stress else { continue };
            for t in [self.tree_of(j.parent), self.tree_of(j.child)].into_iter().flatten() {
                if let Some(w) = worst.get_mut(t) {
                    *w = kn_math::det::max(*w, s.utilisation);
                }
            }
        }
        for (i, t) in self.trees.iter().enumerate().filter(|(_, t)| !t.asleep) {
            let riders: usize = t.links.iter().map(|l| l.riders.len().max(1)).sum();
            let near = worst.get(i).copied().unwrap_or(0.0);
            let fast = if near < 0.5 {
                "awake bodies whose clump is far from breaking"
            } else {
                "awake bodies whose clump is near breaking"
            };
            kn_math::profile::count(fast, u64::try_from(riders).unwrap_or(0));
            let group = match riders {
                0 | 1 => "awake bodies in groups of 1",
                2..=5 => "awake bodies in groups of 2 to 5",
                6..=20 => "awake bodies in groups of 6 to 20",
                _ => "awake bodies in groups over 20",
            };
            kn_math::profile::count(group, u64::try_from(riders).unwrap_or(0));
        }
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
        for j in self.loops() {
            mark(j.parent);
            mark(j.child);
        }
        for r in &self.ropes {
            for n in &r.nodes {
                mark(n.body);
            }
        }
        // An external row reads its body's turn unless its point is on the axis the body spins about: then the row,
        // its force and moment in world axes, is the same at any angle the body turns to (a tyre's rows written in its
        // hub's frame, `tyres-tracks-rail.md` §4.2, K5). Through a point on the rim, it turns with the body.
        // A step under way knows whether any row is on a body: a drivetrain's are all on its shafts' joints.
        let roster = &self.lone.roster;
        let externals = if roster.called && roster.on_bodies.is_empty() { &[] } else { self.externals.as_slice() };
        for e in externals {
            for side in e.sides.iter().flatten() {
                if let kn_articulation::ExternalSide::Body { body, local, .. } = *side
                    && !self.on_axis(body, local)
                {
                    mark(body);
                }
            }
        }
        read
    }

    /// Whether a contact point on `body`, of radius of curvature `round` about `centre` (the body's coordinates), is
    /// round about the axis of the hinge the body turns on: its centre on that axis, to rounding. For a lone free
    /// body, on its axis of symmetry (`Link::on_symmetry_axis`; #81).
    fn round_on_axis(&self, body: usize, round: f64, centre: DVec3) -> bool {
        round > 0.0 && self.on_axis(body, centre)
    }

    /// Whether a point on `body` (the body's coordinates) is on the axis of the hinge it turns on, to rounding, or for
    /// a lone free body on its axis of symmetry: a point the body's spin does not move.
    fn on_axis(&self, body: usize, centre: DVec3) -> bool {
        let Some(b) = self.bodies.get(body) else { return false };
        let Place::Link { tree, link } = b.place else { return false };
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

    pub(crate) fn tree_of(&self, body: usize) -> Option<usize> {
        match self.bodies.get(body)?.place {
            Place::Link { tree, .. } => Some(tree),
            _ => None,
        }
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
                (p.lambda_n, p.mean) = (0.0, kn_contact::Mean::NONE);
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
                (p.lambda_n, p.mean) = (0.0, kn_contact::Mean::NONE);
                p.lambda_t = [0.0; 2];
            }
        }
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
