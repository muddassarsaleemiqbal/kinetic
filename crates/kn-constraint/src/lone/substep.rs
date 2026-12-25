//! The packed solver's state and its part of each substep, run colour by colour on the thread pool.

use kn_body::Pose;
use kn_math::DVec3;
use rayon::prelude::*;

use super::STILL;
use super::bundle::{Bundle, Lanes, MAX_POINTS};
use super::stages::{Blocks, Context, Stage, place_body};
use super::state::{BodyMass, BodyState};
use super::wide::LANES;
use crate::Scene;
use crate::home::split;
use crate::part::{Islands, Part};
use crate::rows::CONTACT_DAMPING;
use crate::solve::Soft;
use crate::view::View;
use kn_body::Sv;

/// Bodies per task when reading and writing them.
const BODY_CHUNK: usize = 64;
/// Biased passes a substep. A box's face touches at four corners in one plane, one more than the three freedoms
/// they hold (its height and two tilts), and projected Gauss-Seidel converges slowly on such a redundant set
/// (Erleben, *Stable, Robust, and Versatile Multibody Dynamics Animation*, 2004, chapter 6): after one pass the
/// leftover was a small turning that friction made into a sway, and columns of two and three boxes never came to
/// rest (issue #15). Two passes settle every column of one to eight boxes; Box2D's one pass is for two dimensions,
/// where a face touches at two points.
const PUSHES: usize = 2;

/// The packed solver for lone bodies (single free bodies: most of a pile of boxes).
#[derive(Debug, Default)]
pub struct Lone {
    /// Each tree's packed body, or [`STILL`] if it is not an awake lone body.
    pub index: Vec<u32>,
    /// Each packed body's tree.
    pub(crate) trees: Vec<usize>,
    pub(crate) mass: Vec<BodyMass>,
    pub(crate) state: Vec<BodyState>,
    /// The touching pairs left to the general solver, by index in the contact set.
    pub(crate) general: Vec<usize>,
    /// Each contact point's bundle, lane and place in it (`(bundle × 4 + lane) × 4 + point`), or [`STILL`].
    pub(crate) slots: Vec<u32>,
    /// The step's constraints in pair order, before colouring (kept from step to step for its storage).
    pub(crate) heads: Vec<super::bundle::Head>,
    /// Each constraint's bodies and points, as last coloured, and each bundle's lanes' constraints then: kept
    /// while the constraints stay the same.
    pub(crate) keys: Vec<(u32, u32, usize, usize)>,
    pub(crate) layout: Vec<[Option<usize>; super::wide::LANES]>,
    /// The constraints, four to a bundle, grouped by colour.
    pub(crate) bundles: Vec<Bundle>,
    /// Each bundle's points' place in the contact set and its still sides' poses.
    pub(crate) lanes: Vec<Lanes>,
    /// Each colour's range in `bundles`.
    pub(crate) colours: Vec<(usize, usize)>,
    /// Whether the last colour is the overflow, solved in order on one thread.
    pub(crate) overflow: bool,
    /// Packed bodies the general solver's rows also touch: their state is handed across around its passes.
    pub(crate) shared: Vec<usize>,
    /// The awake trees the general solver integrates (every awake tree that is not packed).
    pub general_trees: Vec<usize>,
    /// Whether each tree is one of them: asked some ten times a row a substep.
    pub(crate) is_general: Vec<bool>,
    /// Those of them whose joints this substep moves by their end rates (`substep.rs`, `Scene::mark_by_end_rate`), sorted.
    pub end_trees: Vec<usize>,
    /// Simple 2-body point-to-point ropes solved inside the packed solver.
    pub(crate) ropes: Vec<super::ropes::LoneRope>,
    /// Ropes left to the general solver (multi-span, drums/sheaves, or touching general trees).
    pub(crate) general_ropes: Vec<usize>,
    /// Each packed body, whether a rope the general solver takes holds it: its contacts are the general solver's, their
    /// normals against static or packed bodies solved in the rope's block (`rows.rs`, `Kind::Normal`'s `tied`).
    pub(crate) tied: Vec<bool>,
    /// Each packed body, whether a machine the general solver takes, over a thousand times its mass, presses on it: its
    /// contacts are the general solver's (`constraint.rs`).
    pub(crate) squeezed: Vec<bool>,
    /// Each packed body's first and last constraint in solving order (`bundle × LANES + lane`, or [`STILL`]), and
    /// the packed bodies in none, as last laid out.
    pub(crate) first: Vec<u32>,
    pub(crate) last: Vec<u32>,
    pub(crate) loose: Vec<u32>,
    /// Whether each packed body is held by something that is none of the packed constraints: a rope, or a row of the general
    /// solver's.
    pub(crate) tethered: Vec<bool>,
    /// The packed bodies' trees at the last step's end, and whether `mass` and `state` still hold those trees
    /// exactly as `lone_gather` would read them: nothing has touched a tree since (every change through the
    /// world's interface, a tree falling asleep, clears it), no body was frozen and none had a force on it.
    pub(crate) kept: Vec<usize>,
    /// Each touching pair's sides and its number of constraints, as last planned (kept for its storage).
    pub(crate) plan: Vec<(super::constraint::Side, super::constraint::Side, u32)>,
    /// Each tree's speed for the sleep update as the step's end left it (`kn_articulation::speed`), found for the packed
    /// trees in `lone_finish`'s pass.
    pub speeds: Vec<(Option<bool>, bool)>,
    /// The loose heaps, solved apart (`single.rs`).
    pub(crate) single: super::single::Single,
    /// Whether `mass` and `state` still hold the packed trees exactly as a gather would read them; the world clears
    /// it whenever it changes a tree.
    pub resident: bool,
    /// Whether its constraints have been packed since it was made (a clone's are not: it is made afresh).
    pub planned: bool,
    /// What the step asks of every joint and external row, asked once (`roster.rs`).
    pub roster: crate::Roster,
    /// The general solver's islands for the step, found at its first substep (`part.rs`).
    pub(crate) islands: crate::part::Islands,
    /// A step whose fast bodies took finer substeps of their own (`multirate.rs`): their contact points' impulses,
    /// as the step's coarse substep keeps them, `(point, normal, friction)`, written over the coarse solve's in
    /// `lone_store`; and each composite's riders' impulses the fine substeps changed from the coarse solve's,
    /// `(tree, rider, change)` sorted, added in `lone_finish`.
    pub(crate) fine: Vec<(usize, f64, [f64; 2])>,
    pub(crate) adjust: Vec<(usize, Option<usize>, Sv)>,
}

impl Clone for Lone {
    /// The packed solver holds only one step's working state, rebuilt at every step's start.
    fn clone(&self) -> Self {
        Self::default()
    }
}

impl Lone {
    /// Marks the packed bodies a rope or a general row holds, by the ropes and the rows just packed.
    pub(crate) fn tether(&mut self) {
        self.tethered.clear();
        self.tethered.resize(self.trees.len(), false);
        let roped = self.ropes.iter().flat_map(|r| [r.a, r.b]).filter_map(|i| usize::try_from(i).ok());
        for i in self.shared.iter().copied().chain(roped) {
            if let Some(slot) = self.tethered.get_mut(i) {
                *slot = true;
            }
        }
    }

    /// The work the last step had on jointed trees outside the island with the most of it, in contact rows: what other
    /// threads can take from the one with that island. None before the first step, and after a restore.
    #[must_use]
    pub fn work_apart(&self) -> usize {
        self.islands.work_apart()
    }

    /// Whether packed body `i` is held by a rope the general solver takes ([`Lone::tied`]).
    pub(crate) fn is_tied(&self, i: u32) -> bool {
        usize::try_from(i).ok().and_then(|i| self.tied.get(i)).copied().unwrap_or(false)
    }

    /// Whether packed body `i` is pressed on by a machine far heavier ([`Lone::squeezed`]).
    pub(crate) fn is_squeezed(&self, i: u32) -> bool {
        usize::try_from(i).ok().and_then(|i| self.squeezed.get(i)).copied().unwrap_or(false)
    }

    /// Whether tree `t` is a packed body.
    pub(crate) fn tree_packed(&self, t: usize) -> bool {
        self.index.get(t).is_some_and(|&i| i != STILL)
    }

    /// Whether tree `t` is a packed body a general rope holds.
    pub(crate) fn tree_tied(&self, t: usize) -> bool {
        self.index.get(t).is_some_and(|&i| i != STILL && self.is_tied(i))
    }

    fn body(&self, i: usize) -> Option<(&BodyState, &BodyMass, usize)> {
        Some((self.state.get(i)?, self.mass.get(i)?, *self.trees.get(i)?))
    }

    /// Whether no constraint of the packed solver's holds any body it shares with the general one.
    pub(crate) fn shares_loose_alone(&self) -> bool {
        let free = self.ropes.is_empty() || self.shared.is_empty();
        free && self.shared.iter().all(|i| u32::try_from(*i).is_ok_and(|i| self.loose.binary_search(&i).is_ok()))
    }

    /// Packed body `i`'s free motion's drift over `h` beyond its velocities ([`BodyMass::drift`]).
    pub(crate) fn body_drift(&self, i: u32, h: f64) -> Option<(DVec3, DVec3)> {
        self.mass.get(usize::try_from(i).ok()?).map(|m| m.drift(h))
    }

    /// Lone body `i`'s velocity at the substep's start, `(ω, v)`.
    pub(crate) fn body_start(&self, i: u32) -> Option<Sv> {
        self.mass.get(usize::try_from(i).ok()?).map(super::state::BodyMass::start_velocity)
    }
}

/// What a body shared with the general solver hands over between that one's passes, where no constraint of the packed solver's holds
/// it (`part/passes.rs`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Hand {
    /// Its velocities, to its tree.
    Out,
    /// They come back.
    Back,
    /// They come back, it takes its position by them, and its tree has that.
    Placed,
    /// Its pose comes back, and its velocities go out again.
    Posed,
}

impl Part<'_> {
    /// Hands over the packed bodies `shared` with this part.
    pub(crate) fn hand(&mut self, shared: &[usize], what: Hand) {
        let (lone, h) = (self.lone, self.h);
        for &i in shared {
            let Some((s, m, t)) = lone.body(i) else { continue };
            let Some(t) = self.trees.get_mut(t) else { continue };
            match what {
                Hand::Out => s.write_velocity(t),
                Hand::Back => s.read_velocity(t),
                Hand::Placed => {
                    s.read_velocity(t);
                    place_body(s, m, h);
                    s.write_pose(m, t);
                }
                Hand::Posed => {
                    s.read_pose(m, t);
                    s.write_velocity(t);
                }
            }
        }
    }
}

impl Scene<'_> {
    /// Reads the lone bodies from their trees at the step's start.
    pub fn lone_gather(&mut self) {
        let lone = &mut self.lone;
        // The bodies the last step left, unchanged since: their packed state is already what a gather reads.
        if lone.resident && lone.kept == lone.trees {
            return;
        }
        let trees = &self.trees;
        // The arrays are kept from step to step and written in one pass on the thread pool, each body once (filled
        // with defaults first, one thread wrote a 10,000-box pile's first arrays alone before the pool wrote them).
        lone.trees
            .par_iter()
            .with_min_len(BODY_CHUNK)
            .map(|&t| {
                let t = trees.get(t);
                (t.map_or_else(BodyMass::still, BodyMass::of), t.map_or_else(BodyState::default, BodyState::of))
            })
            .unzip_into_vecs(&mut lone.mass, &mut lone.state);
    }

    /// Integrates the lone bodies' free motion over the substep, and gives the shared bodies' trees what the
    /// general solver reads.
    pub(crate) fn lone_free(&mut self, h: f64) {
        let g = self.settings.gravity;
        let lone = &mut self.lone;
        let (first, tethered) = (&lone.first, &lone.tethered);
        let single = &lone.single;
        let bodies = lone.mass.par_iter().zip(&lone.state).enumerate().with_min_len(BODY_CHUNK);
        bodies
            .filter(|(i, _)| !single.takes(*i))
            .for_each(|(i, (m, s))| m.integrate(s, g, h, super::is_held(i, first, tethered)));
        for &i in &self.lone.shared {
            let Some((s, m, t)) = self.lone.body(i) else { continue };
            if let Some(t) = self.trees.get_mut(t) {
                s.hand_out_start(m, t);
            }
        }
    }

    /// The bodies shared with the general solver, by the part that has each one's tree.
    pub(crate) fn shared_by_part(&self, islands: &Islands) -> Vec<Vec<usize>> {
        let mut out = vec![Vec::new(); islands.parts.len()];
        for &i in &self.lone.shared {
            let part = self.lone.trees.get(i).and_then(|&t| islands.place.get(t)).map(|p| usize::try_from(p.0));
            if let Some(Ok(part)) = part
                && let Some(list) = out.get_mut(part)
            {
                list.push(i);
            }
        }
        out
    }

    /// Hands the shared bodies' velocities (`velocity`) or poses to the general solver's trees.
    pub(crate) fn lone_hand_out(&mut self, velocity: bool) {
        for &i in &self.lone.shared {
            let Some((s, m, t)) = self.lone.body(i) else { continue };
            if let Some(t) = self.trees.get_mut(t) {
                if velocity {
                    s.write_velocity(t);
                } else {
                    s.write_pose(m, t);
                }
            }
        }
    }

    /// Takes the shared bodies' velocities or poses back from the general solver's trees.
    pub(crate) fn lone_take_back(&mut self, velocity: bool) {
        for &i in &self.lone.shared {
            let Some((s, m, t)) = self.lone.body(i) else { continue };
            if let Some(t) = self.trees.get(t) {
                if velocity {
                    s.read_velocity(t);
                } else {
                    s.read_pose(m, t);
                }
            }
        }
    }

    /// Runs a sequence of the packed solver's stages on the thread pool.
    fn lone_run(&mut self, stages: &[Stage]) {
        let h = self.substep();
        let soft = Soft::new(self.contact_hertz(), CONTACT_DAMPING, h);
        let lone = &mut self.lone;
        let unsettled = std::sync::atomic::AtomicU64::new(0);
        let cx = Context {
            g: self.settings.gravity,
            state: &lone.state,
            bodies: self.bodies,
            mass: &lone.mass,
            lanes: &lone.lanes,
            points: self.contacts.points(),
            ropes: self.ropes,
            first: &lone.first,
            last: &lone.last,
            loose: &lone.loose,
            tethered: &lone.tethered,
            single: &lone.single,
            h,
            soft,
            sweeps: self.settings.contact_sweeps,
            bias_sweeps: self.settings.bias_sweeps,
            unsettled: &unsettled,
        };
        Blocks::new(&mut lone.bundles, &lone.colours, lone.overflow, &mut lone.ropes).run(stages, &cx);
        *self.unsettled += unsettled.into_inner();
    }

    fn colours(&self) -> core::ops::Range<usize> {
        0..self.lone.colours.len()
    }

    /// The constraints' rows for the step (on its `first` substep) or their anchors for the substep, then the warm
    /// start.
    pub(crate) fn lone_begin(&mut self, first: bool) {
        let mut stages: Vec<Stage> = Vec::with_capacity(self.lone.colours.len() + 1);
        if !self.lone.ropes.is_empty() {
            stages.push(Stage::RopeWarm { first });
        }
        stages.extend(self.colours().map(|colour| Stage::Warm { colour, first, free: false }));
        self.lone_run(&stages);
    }

    /// The biased passes, then the bodies' positions.
    pub(crate) fn lone_push(&mut self) {
        let has_ropes = !self.lone.ropes.is_empty();
        let mut stages: Vec<Stage> = Vec::new();
        for _ in 0..PUSHES {
            if has_ropes {
                stages.push(Stage::RopeSolve);
            }
            stages.extend(self.colours().map(|colour| Stage::Solve { colour, bias: true, place: false }));
        }
        stages.push(Stage::Integrate);
        self.lone_run(&stages);
    }

    /// The relaxing pass.
    pub(crate) fn lone_settle(&mut self) {
        let mut stages: Vec<Stage> = Vec::with_capacity(self.lone.colours.len() + 1);
        if !self.lone.ropes.is_empty() {
            stages.push(Stage::RopeSolve);
        }
        stages.extend(self.colours().map(|colour| Stage::Solve { colour, bias: false, place: false }));
        self.lone_run(&stages);
    }

    /// Whether the packed solver has the step to itself: no awake tree for the general solver, no pair left to it,
    /// no body shared with it, and no general ropes. Then the general solver has no row in any substep (a loop joint
    /// or coupling is always within or between trees the general solver takes), and every substep's stages run in one
    /// broadcast.
    pub fn lone_alone(&self) -> bool {
        self.lone.general_trees.is_empty()
            && self.lone.general.is_empty()
            && self.lone.shared.is_empty()
            && self.lone.general_ropes.is_empty()
            && self.externals.is_empty()
    }

    /// Every substep of a step the packed solver has to itself ([`Scene::lone_alone`]), in one broadcast on the
    /// thread pool: each substep's free motion, rows and warm start, biased passes, positions and relaxing pass.
    pub fn lone_steps(&mut self, substeps: usize) {
        let mut stages = Vec::new();
        for k in 0..substeps {
            self.push_substep(&mut stages, k == 0);
        }
        self.lone_run(&stages);
    }

    /// One substep of a step the packed solver has to itself, its first if `first`.
    pub(crate) fn lone_substep(&mut self, first: bool) {
        let mut stages = Vec::new();
        self.push_substep(&mut stages, first);
        self.lone_run(&stages);
    }

    /// A substep's stages: its free motion, rows and warm start, biased passes, positions and relaxing pass.
    fn push_substep(&self, stages: &mut Vec<Stage>, first: bool) {
        let colours = self.colours();
        if !self.lone.ropes.is_empty() {
            stages.push(Stage::Free);
            stages.push(Stage::RopeWarm { first });
            stages.extend(colours.clone().map(|colour| Stage::Warm { colour, first, free: false }));
            for _ in 0..PUSHES {
                stages.push(Stage::RopeSolve);
                stages.extend(colours.clone().map(|colour| Stage::Solve { colour, bias: true, place: false }));
            }
            stages.push(Stage::Integrate);
            stages.push(Stage::RopeSolve);
            stages.extend(colours.map(|colour| Stage::Solve { colour, bias: false, place: false }));
        } else {
            if !self.lone.loose.is_empty() {
                stages.push(Stage::Loose);
            }
            stages.extend(colours.clone().map(|colour| Stage::Warm { colour, first, free: true }));
            for pass in 0..PUSHES {
                let place = pass + 1 == PUSHES;
                stages.extend(colours.clone().map(|colour| Stage::Solve { colour, bias: true, place }));
            }
            stages.extend(colours.map(|colour| Stage::Solve { colour, bias: false, place: false }));
        }
    }

    /// Writes every lone body's state into its tree at the step's end, leaving the packed state as the next step's
    /// gather would read it back, and, when `speeds`, each packed tree's speed for the sleep update (which runs once a
    /// detection span: `kn-physics`, `world/step.rs`); a body that could not be integrated is put to sleep. Every
    /// tree's applied forces, which were the step's, are cleared in the same pass.
    ///
    /// Returns whether any packed body left the bounds its contacts were found for, as `escaped` (its body, and its
    /// new pose, velocity and angular velocity) tells: read here, in the pass that writes the pose, not in one of
    /// its own.
    pub fn lone_finish(
        &mut self,
        speeds_wanted: bool,
        escaped: impl Fn(usize, (Pose, kn_math::DVec3, kn_math::DVec3)) -> bool + Sync,
    ) -> bool {
        let mut speeds = core::mem::take(&mut self.lone.speeds);
        let h = self.substep();
        let mut pushed = self.rider_impulses();
        let adjust = core::mem::take(&mut self.lone.adjust);
        if !adjust.is_empty() {
            pushed.extend(adjust);
            pushed.sort_by_key(|&(tree, rider, _)| (tree, rider));
        }
        let lone = &self.lone;
        let g = self.settings.gravity;
        let left = core::sync::atomic::AtomicBool::new(false);
        let all_kept = core::sync::atomic::AtomicBool::new(true);
        let stopped = core::sync::atomic::AtomicU64::new(0);
        speeds.resize(self.trees.len(), (None, false));
        let runs = crate::runs(self.trees.len(), self.trees_a_task(BODY_CHUNK), &lone.general_trees);
        let pieces = runs.iter().zip(split(self.trees, &runs)).zip(split(&mut speeds, &runs));
        let one = |(ti, (t, speed_out)): (usize, (&mut kn_articulation::Tree, &mut (Option<bool>, bool)))| {
            if t.asleep {
                *speed_out = (None, false);
                return;
            }
            if t.rigid && t.is_fixed_world() {
                finish_fixed_rigid(ti, t, g, &pushed);
            }
            for l in &mut t.links {
                l.force = kn_math::DVec3::ZERO;
                l.torque = kn_math::DVec3::ZERO;
            }
            let Some(i) = lone.index.get(ti).and_then(|&i| usize::try_from(i).ok()) else {
                *speed_out = (None, false);
                return;
            };
            let Some((s, m, _)) = lone.body(i) else {
                *speed_out = (None, false);
                return;
            };
            if s.stop_if_lost(m) || m.frozen() {
                // A body whose free motion could not be taken, or that the solve left not finite, stops where
                // its substep started, counted, as a general tree does (`substep.rs`, `keep_momenta`).
                stopped.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
            }
            let motion = m.composite.then(|| m.link_motion((s.v.get(), s.w.get()), h));
            s.finish(m, t);
            if let (Some((vb, a)), Some(l)) = (motion, t.links.first_mut()) {
                // A composite's welds' readout reads its link as the general solver leaves it, and each rider's
                // contact impulses over the last substep: the packed constraints' (`rider_impulses`), added to
                // what the general solver's rows recorded (the plan zeroed them, `plan_lone`).
                (l.dyn_.vb, l.dyn_.a) = (vb, a);
                let first = pushed.partition_point(|&(tree, ..)| tree < ti);
                for &(_, rider, impulse) in pushed.get(first..).unwrap_or(&[]).iter().take_while(|p| p.0 == ti) {
                    if let Some(ri) = rider
                        && let Some(r) = l.riders.get_mut(ri)
                    {
                        r.impulse += impulse;
                    }
                }
            }
            if m.frozen() {
                kn_articulation::sleep(t);
            }
            if let Some(l) = t.links.first() {
                // Each body's own bounds: a composite's riders', at their places in the link.
                let (v, w) = (t.root_v, t.root_w);
                let out = if l.riders.is_empty() {
                    escaped(l.body, (l.pose, v, w))
                } else {
                    l.riders.iter().any(|r| {
                        let pose = l.pose.compose(&r.offset);
                        escaped(r.body, (pose, v + w.cross(pose.position - l.pose.position), w))
                    })
                };
                if out {
                    left.store(true, core::sync::atomic::Ordering::Relaxed);
                }
            }
            let kept = !m.frozen()
                && m.force == kn_math::DVec3::ZERO
                && m.torque == kn_math::DVec3::ZERO
                && m.levers == kn_math::DMat3::ZERO;
            if !kept {
                all_kept.store(false, core::sync::atomic::Ordering::Relaxed);
            }
            *speed_out = if speeds_wanted { kn_articulation::speed(t) } else { (None, false) };
        };
        crate::at_home(pieces, |((run, trees), speeds)| run.clone().zip(trees.iter_mut().zip(speeds)).for_each(one));
        *self.faults += stopped.into_inner();
        let lone = &mut self.lone;
        lone.resident = all_kept.into_inner();
        lone.speeds = speeds;
        lone.kept.clone_from(&lone.trees);
        left.into_inner()
    }

    /// Each packed composite's riders' contact impulses over the last substep, as `(tree, rider, impulse)` sorted by
    /// tree: each point's impulse (its constraint's accumulated normal and friction impulses, which the substep's warm
    /// start began from the last), on the side it acts on, as a spatial impulse about its link's centre of mass at the
    /// substep's start, as the general solver records a row's on a rider (`substep.rs`, `record_impulses`).
    fn rider_impulses(&self) -> Vec<(usize, Option<usize>, Sv)> {
        let lone = &self.lone;
        let has_fixed = self.trees.iter().any(|t| t.rigid && !t.asleep && t.is_fixed_world());
        if !has_fixed && !lone.mass.iter().any(|m| m.composite) {
            return Vec::new();
        }
        let bodies = self.bodies;
        let trees = &*self.trees;
        let resolve = |packed: u32, body: u32| -> Option<(usize, Option<usize>, DVec3)> {
            if packed != STILL {
                let idx = usize::try_from(packed).ok()?;
                if !lone.mass.get(idx)?.composite {
                    return None;
                }
                let entry = usize::try_from(body).ok().and_then(|i| bodies.get(i))?;
                let tree = *lone.trees.get(idx)?;
                return Some((tree, Some(entry.rider?.index), DVec3::ZERO));
            }
            if !has_fixed {
                return None;
            }
            let entry = usize::try_from(body).ok().and_then(|i| bodies.get(i))?;
            let kn_body::Place::Link { tree, link: 0 } = entry.place else { return None };
            let t = trees.get(tree)?;
            if !(t.rigid && !t.asleep && t.is_fixed_world()) {
                return None;
            }
            let link_pose = t.links.first()?.pose;
            let shift = entry.pose_in(link_pose).position - link_pose.position;
            Some((tree, entry.rider.map(|r| r.index), shift))
        };
        let mut out: Vec<(usize, Option<usize>, usize, usize, Sv)> = lone
            .bundles
            .par_chunks(64)
            .zip(lone.lanes.par_chunks(64))
            .enumerate()
            .flat_map(|(ci, (cb, cl))| {
                let mut local = Vec::new();
                for (k, (c, cold)) in cb.iter().zip(cl).enumerate() {
                    let any_side = c.a.iter().chain(&c.b).any(|&p| {
                        if p == STILL {
                            has_fixed
                        } else {
                            usize::try_from(p).ok().and_then(|i| lone.mass.get(i)).is_some_and(|m| m.composite)
                        }
                    });
                    if !any_side {
                        continue;
                    }
                    let bi = ci * 64 + k;
                    let (n, [t1, t2]) = (c.n.lanes(), c.t.map(|t| t.lanes()));
                    for (lane, ((&a, &b), &[body_a, body_b])) in c.a.iter().zip(&c.b).zip(&cold.bodies).enumerate() {
                        let count =
                            c.count.get(lane).and_then(|&k| usize::try_from(k).ok()).unwrap_or(0).min(MAX_POINTS);
                        let world = |v: DVec3| {
                            let (n, t1, t2) = (n.get(lane), t1.get(lane), t2.get(lane));
                            n.zip(t1).zip(t2).map_or(DVec3::ZERO, |((n, t1), t2)| *n * v.x + *t1 * v.y + *t2 * v.z)
                        };
                        for (side_i, (packed, body, sign, b_side)) in
                            [(a, body_a, -1.0, false), (b, body_b, 1.0, true)].into_iter().enumerate()
                        {
                            let Some((tree, rider, shift)) = resolve(packed, body) else { continue };
                            let mut total = Sv::ZERO;
                            for q in c.points.iter().take(count) {
                                let [l0, l1, l2] = q.lambda.map(|w| w.lane(lane));
                                let j = world(DVec3::new(l0, l1, l2)) * sign;
                                let arm = if b_side { q.rb } else { q.ra }
                                    .lanes()
                                    .get(lane)
                                    .copied()
                                    .map_or(DVec3::ZERO, world)
                                    + shift;
                                total += Sv::new(arm.cross(j), j);
                            }
                            local.push((tree, rider, bi, lane * 2 + side_i, total));
                        }
                    }
                }
                local
            })
            .collect();
        // Also record packed ropes' last-substep impulses on composite and fixed-world riders.
        let rope_base = lone.bundles.len();
        for (ri, r) in lone.ropes.iter().enumerate() {
            let [body_a, body_b] = r.bodies;
            for (side_i, (packed, body, b_side)) in [(r.a, body_a, false), (r.b, body_b, true)].into_iter().enumerate()
            {
                let Some((tree, rider, shift)) = resolve(packed, body) else { continue };
                let imp = r.spatial_impulse(b_side);
                let shifted = Sv::new(imp.ang + shift.cross(imp.lin), imp.lin);
                out.push((tree, rider, rope_base + ri, side_i, shifted));
            }
        }
        out.par_sort_unstable_by_key(|&(tree, rider, bi, slot, _)| (tree, rider, bi, slot));
        out.into_iter().map(|(tree, rider, _, _, total)| (tree, rider, total)).collect()
    }

    /// Keeps the constraints' impulses with the contact points and packed ropes for the next step.
    pub fn lone_store(&mut self) {
        let h = self.substep();
        let lone = &self.lone;
        let slots = &lone.slots;
        self.contacts.points_mut().par_iter_mut().zip(slots.par_iter()).with_min_len(BODY_CHUNK).for_each(
            |(p, &slot)| {
                let Some(slot) = (slot != STILL).then(|| usize::try_from(slot).ok()).flatten() else { return };
                let (bundle, lane, k) = (slot / (LANES * MAX_POINTS), slot / MAX_POINTS % LANES, slot % MAX_POINTS);
                let found = lone.bundles.get(bundle).and_then(|c| c.impulses(lane, k));
                if let Some((n, t)) = found {
                    (p.lambda_n, p.lambda_t, p.blow, p.mean) = (n, t, 0.0, kn_contact::Mean::NONE);
                }
            },
        );
        for (p, n, t) in core::mem::take(&mut self.lone.fine) {
            if let Some(point) = self.contacts.points_mut().get_mut(p) {
                (point.lambda_n, point.lambda_t, point.blow, point.mean) = (n, t, 0.0, kn_contact::Mean::NONE);
            }
        }
        let lone = &self.lone;
        for r in &lone.ropes {
            if let Some(seg) = self.ropes.get_mut(r.rope_idx).and_then(|rope| rope.segments.first_mut()) {
                seg.lambda = r.lambda;
                seg.lambda_step = h;
                seg.span = r.span;
            }
        }
    }
}

/// Populates a fixed-to-world rigid composite's dynamics and rider impulses for its welds' readout.
fn finish_fixed_rigid(ti: usize, t: &mut kn_articulation::Tree, g: DVec3, pushed: &[(usize, Option<usize>, Sv)]) {
    let Some(l) = t.links.first_mut() else { return };
    let mut f_ext = Sv::new(l.torque, g * l.mass + l.force);
    for r in &l.riders {
        let arm = l.pose.rotation * r.offset.position;
        f_ext += Sv::new(arm.cross(r.force) + r.torque, r.force);
    }
    l.dyn_.at = l.pose.position;
    l.dyn_.vb = Sv::ZERO;
    l.dyn_.a = Sv::ZERO;
    l.dyn_.c = Sv::ZERO;
    l.dyn_.pa = -f_ext;
    l.dyn_.pa1 = -f_ext;
    let first = pushed.partition_point(|&(tree, ..)| tree < ti);
    for &(_, rider, impulse) in pushed.get(first..).unwrap_or(&[]).iter().take_while(|p| p.0 == ti) {
        l.dyn_.impulse += impulse;
        if let Some(ri) = rider
            && let Some(r) = l.riders.get_mut(ri)
        {
            r.impulse += impulse;
        }
    }
}
