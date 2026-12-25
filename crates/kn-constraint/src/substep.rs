//! One substep of the constraint solve: the trees' free motion, the rows built and prepared, the packed and the
//! general solvers taking turns through the warm start, the biased passes, the positions, the projection and the
//! relaxing pass, and the impulses kept.

use rayon::prelude::*;

use kn_articulation::{JointKind, JointPlace, Smooth, sleep};
use kn_body::profile::phase;
use kn_body::{Place, Sv};
use kn_math::DVec3;

use crate::Scene;
use crate::closed::free_and_unpushed;
use crate::held::{leaned, start};
use crate::part::{Islands, NO_PART};
use crate::rows::moving;

/// Trees per task on the thread pool, at least: one, because a tree's cost runs with its links, from one (a wheel)
/// to a thousand (a crane), and twenty cranes' trees in chunks of 64 ran on one thread. Rayon splits the work only
/// as threads ask for it, so a world of small trees is not cut into a task each.
const TREE_CHUNK: usize = 1;

/// The awake trees the general solver takes (`general`, sorted), each with its index, in index order: what each
/// per-tree pass works on, gathered so the pass is split over them alone. Split over every tree of the world, a
/// world of a few machines among hundreds of lone bodies (scene A: two trees of 607) handed the thread pool a task a
/// few lone bodies long for each machine's, and each pass paid for the hand-overs (spike `achain`).
fn general_awake<'t>(
    trees: &'t mut [kn_articulation::Tree],
    general: &[usize],
) -> Vec<(usize, &'t mut kn_articulation::Tree)> {
    let mut out = Vec::with_capacity(general.len());
    let mut wanted = general.iter().copied().peekable();
    for (ti, t) in trees.iter_mut().enumerate() {
        while wanted.next_if(|&g| g < ti).is_some() {}
        if wanted.next_if_eq(&ti).is_some() && !t.asleep {
            out.push((ti, t));
        }
    }
    out
}

/// Whether a tree's rates, velocities and poses are all finite.
fn finite(t: &kn_articulation::Tree) -> bool {
    t.root_sv.lin.is_finite()
        && t.root_sv.ang.is_finite()
        && t.links
            .iter()
            .all(|l| l.qd.is_finite() && l.v.lin.is_finite() && l.v.ang.is_finite() && l.pose.position.is_finite())
}

/// The share of a joint's inertia in a substep's solve, its own with its drive line's `h c`, over which the line is stiff
/// ([`Scene::mark_by_end_rate`]): half, where the joint's own motion through the substep is as much the line's as its
/// inertia's.
const STIFF: f64 = 0.5;
/// How nearly along a slider a contact must push to stand on its line, the cosine of the angle between them: 60°.
const ALONG: f64 = 0.5;

/// Keeps a tree's solved momenta (and a free root's velocities) through a substep `h` under gravity `g`. A state the solve left not
/// finite goes no further: the tree stops where the substep started, and 1 is returned, as for a failed free motion (the fuzzer
/// found non-finite velocities read out).
pub(crate) fn settle_momenta(
    t: &mut kn_articulation::Tree,
    statics: &[kn_body::Pose],
    (g, h): (DVec3, f64),
    smooth: Smooth,
) -> u64 {
    if t.is_free() {
        t.root_w = t.root_sv.ang;
        t.root_v = t.root_sv.lin;
    }
    t.keep_momenta(statics, g, h, smooth);
    if finite(t) {
        return 0;
    }
    t.restore_start(statics);
    sleep(t);
    1
}

/// What a tree's free motion over a substep is taken with.
pub(crate) struct FreeMotion<'a> {
    /// Each tree's link's drive and its damping.
    drives: &'a std::collections::BTreeMap<(usize, usize), (f64, f64)>,
    /// The trees that springs on their own joints hold up, in order ([`crate::Roster`]).
    sprung: &'a [u32],
    statics: &'a [kn_body::Pose],
    /// Gravity, m/s².
    g: kn_math::DVec3,
    /// The world's set substep, s.
    base: f64,
    /// The substep, s.
    pub(crate) h: f64,
}

impl FreeMotion<'_> {
    /// Takes the tree `ti`, `t`, through it, and finds its operational-space inertia straight after, which reads this tree
    /// alone (`compute_omega`). False if its inertia is singular or its state is no longer finite.
    pub(crate) fn of(&self, ti: usize, t: &mut kn_articulation::Tree) -> bool {
        let &Self { drives, sprung, statics, g, base, h } = self;
        if t.links.is_empty() {
            // No free motion, but its operational-space inertia as `compute_omega` finds it.
            omega(t);
            return true;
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
        let lagging: Option<Vec<kn_math::DVec3>> = t.lags().then(|| t.links.iter().map(|l| l.qd).collect());
        let held = u32::try_from(ti).is_ok_and(|ti| sprung.binary_search(&ti).is_ok());
        if !(if held { t.integrate_held(statics, g, h) } else { t.integrate_free(statics, g, h) }) {
            return false;
        }
        if let Some(before) = lagging {
            t.catch(&before, statics, g, h);
        }
        omega(t);
        true
    }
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
        self.mark_by_end_rate(h);
        let drives = phase("free.drives", || self.drives());
        let sprung = self.lone.roster.sprung.clone();
        let free = FreeMotion { drives: &drives, sprung: &sprung, statics, g, base, h };
        let work = general_awake(self.trees.as_mut_slice(), &self.lone.general_trees);
        let joints = &*self.joints;
        let moved = crate::home::at_home(work, |(ti, t)| {
            let start = start(t, joints);
            let failed = !free.of(ti, t);
            (start.map(|t| (ti, t)), failed.then_some(ti), leaned(t).collect::<Vec<_>>())
        });
        let (mut starts, mut failed, mut held) = (Vec::new(), Vec::new(), Vec::new());
        for (start, fails, leans) in moved {
            starts.extend(start);
            failed.extend(fails);
            held.extend(leans);
        }
        // What the held forces alone flung out of all bounds has its free motion without them.
        let (failed, again) = self.take_back_flung(starts, &free, failed);
        if again {
            held = self.trees.iter().flat_map(leaned).collect();
        }
        for tree in failed {
            // A singular inertia or a state no longer finite: the tree stops where it started, counted.
            if let Some(t) = self.trees.get_mut(tree) {
                t.restore_start(statics);
                sleep(t);
                *self.faults += 1;
            }
        }
        self.keep_leaned(held, h);
    }

    /// One substep. The packed solver (lone bodies' contacts) and the general one (every other row) take turns in
    /// each pass; the bodies they share are handed across between them (see `lone.rs`). The general solver's
    /// passes run island by island on the thread pool (`part.rs`), and its per-tree work tree by tree.
    pub fn substep_once(&mut self, h: f64, first: bool, last: bool) {
        self.call_roster();
        let flights = self.flights();
        self.keep_turned();
        // Each tree's free motion and then its operational-space inertia, in one pass (`integrate_trees`).
        phase("sub.free", || self.integrate_trees(h));
        self.lone_free(h);
        if first {
            phase("sub.islands", || self.find_islands());
        }
        let mut islands = core::mem::take(&mut self.lone.islands);
        phase("sub.rows", || {
            self.advance_ropes();
            self.build_rows(&mut islands);
        });
        if flights.is_empty() && !islands.told && self.lone.shares_loose_alone() {
            self.passes_at_once(&mut islands, h, (first, last));
            self.lone.islands = islands;
            return;
        }
        phase("sub.prepare", || self.run_parts(&mut islands, |p, rows, blocks| p.prepare(rows, blocks)));
        self.lone_begin(first);
        self.lone_hand_out(true);
        phase("sub.biased", || {
            self.run_parts(&mut islands, |p, rows, blocks| {
                p.warm_start(rows);
                p.sweep(rows, blocks, true);
            });
        });
        self.lone_take_back(true);
        if !self.externals.is_empty() {
            self.move_externals(&mut islands.rows, h);
            self.run_parts(&mut islands, |p, _, _| p.move_springs(h));
        }
        self.lone_push();
        phase("sub.positions", || self.integrate_positions(h));
        self.lone_hand_out(false);
        phase("sub.project", || {
            self.run_parts(&mut islands, |p, rows, blocks| p.project(rows, blocks, h));
        });
        if !self.externals.is_empty() {
            self.measure_externals(&mut islands.rows, h);
            self.run_parts(&mut islands, |p, _, _| p.measure_springs());
        }
        self.lone_take_back(false);
        self.lone_settle();
        self.lone_hand_out(true);
        phase("sub.relax", || self.run_parts(&mut islands, |p, rows, blocks| p.sweep(rows, blocks, false)));
        self.lone_take_back(true);
        phase("sub.momenta", || {
            self.mark_closed(&islands);
            self.keep_momenta(h);
            self.keep_flights(flights, &islands.rows, h);
        });
        // Before the impulses are stored: the loop joints still hold what this substep's free motion applied.
        if last {
            self.run_parts(&mut islands, |p, rows, _| p.record_impulses(rows));
        }
        self.store_impulses(&islands);
        self.lone.islands = islands;
    }

    /// A substep's passes from its rows on where the general solver shares no body with the packed one but such as no constraint of
    /// that one's holds, a crate in someone's hands: the packed solver's own, then each island's all at once (`part/passes.rs`), with
    /// what those bodies take from pass to pass, then the trees no row touches.
    fn passes_at_once(&mut self, islands: &mut Islands, h: f64, (first, last): (bool, bool)) {
        self.lone_begin(first);
        self.lone_push();
        self.lone_settle();
        let (joined, g, statics) = (self.joined_outside(), self.settings.gravity, self.statics);
        let shared = self.shared_by_part(islands);
        let left = phase("sub.passes", || {
            self.run_parts(islands, |p, rows, blocks| p.passes((rows, blocks), (&joined, &shared), (g, h, last)))
        });
        *self.faults += left.iter().map(|l| l.faults).sum::<u64>();
        let place = &islands.place;
        let alone = |i: usize| place.get(i).is_none_or(|p| p.0 == NO_PART);
        let mut rest = general_awake(self.trees.as_mut_slice(), &self.lone.general_trees);
        rest.retain(|(i, _)| alone(*i));
        let faults: u64 = rest
            .par_iter_mut()
            .with_min_len(TREE_CHUNK)
            .map(|(i, t)| {
                t.integrate_positions(statics, h);
                t.closed = free_and_unpushed(t) && !joined.contains(i);
                settle_momenta(t, statics, (g, h), Smooth::Free)
            })
            .sum();
        *self.faults += faults;
        phase("sub.store", || self.put_down(&islands.rows, left.into_iter().map(|l| l.kept).collect(), h));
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

    /// Moves every awake tree the general solver takes on from its free motion's end by its solved velocities, on
    /// the thread pool (each tree on its own).
    fn integrate_positions(&mut self, h: f64) {
        let statics = self.statics;
        general_awake(self.trees.as_mut_slice(), &self.lone.general_trees)
            .par_iter_mut()
            .with_min_len(TREE_CHUNK)
            .for_each(|(_, t)| t.integrate_positions(statics, h));
    }

    /// Marks, before the free motion, every link of each tree a stiff drive line or a compliant coupling's rows act on
    /// to move by its end rate this substep ([`kn_articulation::Stage::by_end_rate`]), and of each tree a rigid coupling
    /// ties to one.
    ///
    /// **A stiff drive line** that a contact pushes along (a closed cylinder's under a machine standing on its jacks: its
    /// fall with its rate over [`STIFF`] of its joint's inertia in a substep) is backward Euler: its impulse is `h (F − c q̇₁)`, at the end rate. The rows push back at the substep's
    /// end what the free motion let go, a contact's force above all (`held.rs`), and the free motion does not let go in
    /// proportion: a line this stiff brings its joint to the rate its load allows at once, where a body falls by half
    /// what it ends at. So the joint's travel was not `h` times its end rate, and a joint standing still read a rate:
    /// scene A's jacks, valves closed, stood within a micrometre and read 10 to 13 mm/s for good, their networks told,
    /// rightly, that nothing moved, and their oil held 25 kN more or less than stood on it, the line's fall at that
    /// rate the balance. Moved by its end rate, a joint that stands reads none, and its oil bears its load.
    /// A line that carries a rope's or a tyre's load instead has no such let-go: those are held through the free motion.
    ///
    /// The rows solve the flow the coupled joints' end rates move (`rows.rs`), and the network they stand for commits
    /// what the joints' coordinates moved (`kn-couple`, `Port::settle`): moved on from the free motion's end, a joint
    /// would carry the free motion's `½ h² q̈` past it, a displacement the rows never saw, which in a stiff chamber is
    /// a pressure the next step must take back (1 µm of a 0.24 m bore's travel is 100 kPa in a litre of oil). Its
    /// free motion ends where its rate takes it instead, so the rows built there (a stop, a loop joint through it) see
    /// where the substep leaves it: moved by its end rate only once the free motion had ended, a light linkage the
    /// free motion swung 0.1 rad across its range sank 55 mm past its stop, and the loop through it opened 32 mm
    /// (scene A, while its linkages were coupled: `kn-physics`, `World::closes_a_loop`).
    ///
    /// The whole tree moves alike: its joints' free motions are no longer damped by the coupled ports' lines, and a
    /// row across a joint moved by its end rate and one moved by the free motion's curvature reads their difference as
    /// an error. A pump shaft's rigid coupling to its engine broke by 23 mm a substep; a steering cylinder held at its
    /// stop beside a sticking pivot's dry friction (`project.rs`, held where its velocity takes it from the substep's
    /// start) left the projection a conflict, and the loop joint between them opened 5 mm.
    fn mark_by_end_rate(&mut self, h: f64) {
        self.lone.end_trees.clear();
        if self.lone.roster.driven.is_empty() && self.couplings.iter().all(|c| c.compliant.is_none()) {
            return;
        }
        let mut marked = vec![false; self.trees.len()];
        let tree_of = |joint: usize| match self.joints.get(joint).map(|j| j.place) {
            Some(JointPlace::Tree { tree, .. }) => Some(tree),
            _ => None,
        };
        let mut any = false;
        let bears = self.bearing_contacts();
        for (j, (tree, link)) in self.driven_joints().filter_map(|j| Some((j, moving(j)?))) {
            // The inverse of the joint's inertia with the line's in it, as the last substep left it.
            let dinv = || self.trees.get(tree).and_then(|t| t.links.get(link)).map_or(0.0, |l| l.dyn_.dinv.x_axis.x);
            let axis = || self.trees.get(tree).and_then(|t| t.links.get(link)).map_or(DVec3::ZERO, |l| l.dyn_.s[0].lin);
            if j.drive_damping > 0.0
                && matches!(j.desc.kind, JointKind::Slider { .. })
                && h * j.drive_damping * dinv() > STIFF
                && bears.iter().any(|(t, n)| *t == tree && n.dot(axis()).abs() > ALONG)
                && let Some(slot) = marked.get_mut(tree)
            {
                *slot = true;
                any = true;
            }
        }
        for c in self.couplings.iter() {
            if c.compliant.as_deref().is_some_and(|k| !k.rows.is_empty()) {
                for tree in c.terms.iter().filter_map(|&(j, _)| tree_of(j)) {
                    if let Some(slot) = marked.get_mut(tree) {
                        *slot = true;
                        any = true;
                    }
                }
            }
        }
        if !any {
            return;
        }
        let mut grew = true;
        while grew {
            grew = false;
            for c in self.couplings.iter().filter(|c| c.compliant.is_none()) {
                let trees = || c.terms.iter().filter_map(|&(j, _)| tree_of(j));
                if trees().any(|t| marked.get(t).copied().unwrap_or(false))
                    && trees().any(|t| marked.get(t).is_some_and(|&m| !m))
                {
                    for t in trees() {
                        if let Some(slot) = marked.get_mut(t) {
                            *slot = true;
                        }
                    }
                    grew = true;
                }
            }
        }
        for (tree, _) in marked.iter().enumerate().filter(|&(_, &m)| m) {
            self.lone.end_trees.push(tree);
            if let Some(t) = self.trees.get_mut(tree) {
                for l in &mut t.links {
                    l.rk.by_end_rate = true;
                }
            }
        }
    }

    /// The normals of the contacts each tree bore on another body or tree through in the last substep, with the tree.
    fn bearing_contacts(&self) -> Vec<(usize, DVec3)> {
        let tree = |body: usize| match self.bodies.get(body).map(|b| b.place) {
            Some(Place::Link { tree, .. }) => Some(tree),
            _ => None,
        };
        let mut out = Vec::new();
        for pair in self.contacts.pairs() {
            let (a, b) = (tree(pair.a), tree(pair.b));
            for p in self.contacts.points_of(pair).iter().filter(|p| a != b && p.lambda_n > 0.0) {
                out.extend([a, b].into_iter().flatten().map(|t| (t, p.normal)));
            }
        }
        out
    }

    /// Keeps each awake general tree's solved momenta (and a free root's velocities), on the thread pool. A state
    /// the solve left not finite goes no further: the tree stops where the substep started, counted, as a failed
    /// free motion does (the fuzzer found non-finite velocities read out).
    fn keep_momenta(&mut self, h: f64) {
        let (statics, g, general) = (self.statics, self.settings.gravity, &self.lone.general_trees);
        let faults: u64 = general_awake(self.trees.as_mut_slice(), general)
            .par_iter_mut()
            .with_min_len(TREE_CHUNK)
            .map(|(_, t)| settle_momenta(t, statics, (g, h), Smooth::Free))
            .sum();
        *self.faults += faults;
    }
}

/// A tree's operational-space inverse inertia for the substep (`kn-articulation`, `omega.rs`), from its free motion's
/// articulated quantities, which hold until the next free motion: an awake general tree's that is not a lone body
/// (a free motion that failed left it asleep).
fn omega(t: &mut kn_articulation::Tree) {
    if !t.asleep && !t.is_lone() {
        t.compute_omega();
    }
}
