//! Which touching pairs the packed solver takes, its constraints of up to four points, their colours, and their
//! bundles of four.

use rayon::prelude::*;

use super::bundle::{Bundle, Head, Lanes, MAX_POINTS};
use super::wide::LANES;
use super::{Lone, STILL};
use crate::home::through;
use kn_math::DVec3;

use crate::Scene;
use kn_body::Place;
use kn_body::Pose;
use kn_contact::ContactPoint;

/// Pairs per task when planning.
const PAIR_CHUNK: usize = 256;
/// Links a task looks through for their trees' kinds, at least.
const LINKS_A_TASK: usize = 256;
/// Colours tried before a constraint goes to the overflow colour, which is solved in order on one thread.
const COLOURS: u32 = 48;
/// Constraints of a colour sorted together by their last sweep counts. Scene G's rubble on one thread: 64 took
/// 2,390 bundle sweeps a step down to 1,906 and its solve from 15.4 ms to 14.1; the whole colour (2,258 bundle
/// sweeps) lost the pile's order and was no faster, 16 and 32 fell between (decisions §97).
const SORT_RUN: usize = 64;

/// What an awake tree is to the solvers, or that it is asleep or empty.
#[derive(Clone, Copy)]
enum Kind {
    Idle,
    Lone,
    General,
}

/// What a side of a touching pair is to the solvers.
#[derive(Clone, Copy)]
enum Role {
    Still(Pose),
    Lone(u32),
    General,
}

/// A packed body a machine of more than this many times its mass touches has all its contacts in the general solver: held
/// between the machine and the ground, it is pressed from both sides with what bears the machine, and with one push in
/// each solver, the one answered a pass after the other, their difference threw 3.6 g at 180 m/s (#43, decisions §970).
const SQUEEZED: f64 = 1_000.0;

/// A side's role as the plan keeps it for each pair: a still side's pose is looked up again only when its pair's
/// constraints are written, so a pair's plan is 20 bytes, not two poses' 130.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Side {
    #[default]
    Still,
    Lone(u32),
    General,
}

impl From<Role> for Side {
    fn from(r: Role) -> Self {
        match r {
            Role::Still(_) => Self::Still,
            Role::Lone(i) => Self::Lone(i),
            Role::General => Self::General,
        }
    }
}

/// The packed solver's bodies and still pose for a pair whose sides have these roles, if it takes the pair: one
/// side lone and the other lone or still. A pair with a general side is the general solver's; two still sides
/// need no solving.
fn packed(ra: Role, rb: Role) -> Option<(u32, u32, Pose)> {
    let side = |r: Role| match r {
        Role::Lone(i) => Some((i, Pose::IDENTITY)),
        Role::Still(p) => Some((STILL, p)),
        Role::General => None,
    };
    let ((a, pa), (b, pb)) = (side(ra)?, side(rb)?);
    (a != STILL || b != STILL).then_some((a, b, if a == STILL { pa } else { pb }))
}

/// A pair's constraints: runs of points sharing a normal (one manifold), at most four to a constraint, as (first
/// point, count, normal).
fn runs(points: &[ContactPoint]) -> impl Iterator<Item = (usize, usize, DVec3)> + '_ {
    let mut k = 0;
    core::iter::from_fn(move || {
        let p = points.get(k)?;
        let same =
            points.get(k..).map_or(0, |r| r.iter().take(MAX_POINTS).take_while(|q| q.normal == p.normal).count());
        let n = same.max(1);
        let run = (k, n, p.normal);
        k += n;
        Some(run)
    })
}

impl Scene<'_> {
    /// A body's role. A packed body (an awake lone tree's) is known from `lone.index` alone, without a look into
    /// its tree, scattered in memory: most sides of a pile's pairs.
    fn role(&self, body: usize, lone: &Lone) -> Role {
        match self.bodies.get(body).map(|b| b.place) {
            Some(Place::Static(s)) => Role::Still(self.statics.get(s).copied().unwrap_or_default()),
            Some(Place::Link { tree, link }) => match lone.index.get(tree).copied() {
                Some(i) if i != STILL => Role::Lone(i),
                _ => match self.trees.get(tree) {
                    Some(t) if t.asleep || t.rigid => Role::Still(
                        t.links.get(link).zip(self.bodies.get(body)).map_or(Pose::IDENTITY, |(l, b)| b.pose_in(l.pose)),
                    ),
                    Some(_) => Role::General,
                    None => Role::Still(Pose::IDENTITY),
                },
            },
            _ => Role::Still(Pose::IDENTITY),
        }
    }

    /// Whether a body has a push-out speed of its own (`BodyEntry::push_out`).
    fn capped(&self, body: usize) -> bool {
        self.bodies.get(body).is_some_and(|b| b.push_out.is_some())
    }

    /// Marks the packed bodies a machine of over [`SQUEEZED`] times their mass touches (`Lone::squeezed`).
    fn plan_squeezed(&self, lone: &mut Lone) {
        lone.squeezed.clear();
        lone.squeezed.resize(lone.trees.len(), false);
        if lone.general_trees.is_empty() {
            return;
        }
        let mass = |body: usize| match self.bodies.get(body).map(|b| b.place) {
            Some(Place::Link { tree, .. }) => {
                self.trees.get(tree).map_or(0.0, |t| t.links.iter().map(|l| l.mass).sum::<f64>())
            }
            _ => 0.0,
        };
        for pair in self.contacts.pairs() {
            let (i, light, heavy) = match (self.role(pair.a, lone), self.role(pair.b, lone)) {
                (Role::Lone(i), Role::General) => (i, pair.a, pair.b),
                (Role::General, Role::Lone(i)) => (i, pair.b, pair.a),
                _ => continue,
            };
            if mass(heavy) > SQUEEZED * mass(light)
                && let Some(slot) = usize::try_from(i).ok().and_then(|i| lone.squeezed.get_mut(i))
            {
                *slot = true;
            }
        }
    }

    /// Shares the packed bodies of `pair` whose contacts the general solver has (a push-out speed of their own, or
    /// squeezed) with it.
    fn share_capped(&self, pair: [usize; 2], lone: &mut Lone) {
        for body in pair {
            if let Role::Lone(i) = self.role(body, lone)
                && (self.capped(body) || lone.is_squeezed(i))
                && let Ok(i) = usize::try_from(i)
            {
                lone.shared.push(i);
            }
        }
    }

    /// Sorts the step's touching pairs between the packed solver (lone bodies and composites, each one rigid body,
    /// against lone, still or static ones) and the general one, packs the former's constraints, and colours them.
    ///
    /// A composite (a single free link with riders) is packed whole and marked [`kn_articulation::Tree::rigid`]: where
    /// the general solver also acts on it (a pair with a general tree, a loop joint, a rope), its rows see it as they
    /// see a lone body, its response its inverse inertia, its state handed across (`substep.rs`). Its riders' impulses
    /// start the step at zero, for its welds' readout: the general solver's rows add theirs over the last substep, the
    /// packed constraints theirs at the step's end (`lone_finish`).
    pub fn plan_lone(&mut self) {
        self.call_roster();
        // Trees touched by a loop joint stay with the general solver even if fixed to the world.
        let looped_tree = self.looped_trees();
        let mut lone = core::mem::take(&mut *self.lone);
        // Each tree's kind, and whether the packed solver moves it whole (`rigid`, its kept impulses cleared), found
        // on the thread pool (each a look into a tree, scattered in memory: one after another, a 10,000-box pile's
        // first step spent 1 ms here) by the threads that keep the trees, then numbered in order.
        let grain = self.trees_a_task(LINKS_A_TASK);
        let kinds = through(self.trees, (grain, &lone.general_trees), |ti, t| {
            let kind = if t.asleep || t.links.is_empty() {
                Kind::Idle
            } else if t.is_packable() {
                Kind::Lone
            } else if t.is_fixed_world() && !looped_tree.get(ti).copied().unwrap_or(false) {
                Kind::Idle
            } else {
                Kind::General
            };
            let composite = t.links.first().is_some_and(|l| !l.riders.is_empty());
            let fixed_still = matches!(kind, Kind::Idle) && !t.asleep && t.is_fixed_world();
            t.rigid = (matches!(kind, Kind::Lone) && composite) || fixed_still;
            if t.rigid {
                for l in &mut t.links {
                    l.dyn_.impulse = kn_body::Sv::ZERO;
                    for r in &mut l.riders {
                        r.impulse = kn_body::Sv::ZERO;
                    }
                }
            }
            kind
        });
        lone.empty(self.trees.len());
        for (ti, kind) in kinds.into_iter().enumerate() {
            match kind {
                Kind::Idle => {}
                Kind::Lone => {
                    if let (Some(slot), Ok(i)) = (lone.index.get_mut(ti), u32::try_from(lone.trees.len())) {
                        *slot = i;
                    }
                    lone.trees.push(ti);
                }
                Kind::General => {
                    lone.general_trees.push(ti);
                    if let Some(slot) = lone.is_general.get_mut(ti) {
                        *slot = true;
                    }
                }
            }
        }
        lone.general.clear();
        self.plan_ropes(&mut lone);
        self.plan_squeezed(&mut lone);
        // Each pair's sides' roles and its number of constraints, found on the thread pool: each is a look into a
        // body's tree, scattered in memory. A packed body a general rope holds has its contacts in the general solver,
        // solved in its rope's block (`Lone::tied`); so has one with a push-out speed of its own, the packed solver
        // pushing every overlap out alike, and one a far heavier machine presses on (`Lone::squeezed`).
        let pairs = self.contacts.pairs();
        let mut plan = core::mem::take(&mut lone.plan);
        let pair_role = |body: usize| match self.role(body, &lone) {
            Role::Lone(i) if lone.is_tied(i) || self.capped(body) || lone.is_squeezed(i) => Role::General,
            r => r,
        };
        pairs
            .par_iter()
            .with_min_len(PAIR_CHUNK)
            .map(|pair| {
                let (ra, rb) = (pair_role(pair.a), pair_role(pair.b));
                let count = packed(ra, rb).map_or(0, |_| runs(self.contacts.points_of(pair)).count());
                (Side::from(ra), Side::from(rb), u32::try_from(count).unwrap_or(u32::MAX))
            })
            .collect_into_vec(&mut plan);
        // The pairs left to the general solver, in order: none in a pile of free bodies, found on the thread pool.
        let general = |&(sa, sb, _): &(Side, Side, u32)| sa == Side::General || sb == Side::General;
        if plan.par_iter().with_min_len(PAIR_CHUNK).any(general) {
            for (pi, p) in plan.iter().enumerate().filter(|(_, p)| general(p)) {
                lone.general.push(pi);
                for side in [p.0, p.1] {
                    if let Side::Lone(i) = side
                        && let Ok(i) = usize::try_from(i)
                    {
                        lone.shared.push(i);
                    }
                }
                self.share_capped(pairs.get(pi).map_or([usize::MAX; 2], |p| [p.a, p.b]), &mut lone);
            }
        }
        let mut heads = core::mem::take(&mut lone.heads);
        self.write_heads(&lone, &plan, &mut heads);
        lone.plan = plan;
        self.plan_joined(&mut lone);
        lone.shared.sort_unstable();
        lone.shared.dedup();
        lone.tether();
        kn_body::profile::phase("plan.heaps", || self.plan_heaps(&mut lone, &mut heads));
        kn_body::profile::phase("plan.colour", || lone.colour(&heads, self.contacts.point_count()));
        // Afresh even where the constraints are the last step's: a body may have come out of a heap.
        lone.find_loose();
        lone.heads = heads;
        lone.planned = true;
        *self.lone = lone;
    }

    /// Takes the loose heaps' constraints out of `heads` (`single.rs`): those with no body that a rope, a joint, an external row or the general solver holds, none
    /// that is a composite, and nothing they touch that is one held still, whose welds read what presses on it.
    fn plan_heaps(&self, lone: &mut Lone, heads: &mut Vec<Head>) {
        let mut single = core::mem::take(&mut lone.single);
        let composite = |i: usize| {
            let tree = lone.trees.get(i).and_then(|&t| self.trees.get(t));
            tree.is_some_and(|t| t.links.first().is_some_and(|l| !l.riders.is_empty()))
        };
        let barred = |i: usize| lone.tethered.get(i).copied().unwrap_or(false) || composite(i);
        let held = self.trees.iter().any(|t| t.rigid && !t.asleep && t.is_fixed_world());
        let outside = |h: &Head| {
            held && h.bodies.iter().any(|&b| {
                let place = usize::try_from(b).ok().and_then(|b| self.bodies.get(b)).map(|b| b.place);
                let Some(Place::Link { tree, .. }) = place else { return false };
                self.trees.get(tree).is_some_and(|t| t.rigid && !t.asleep && t.is_fixed_world())
            })
        };
        single.choose(heads, (lone.trees.len(), self.contacts.point_count()), barred, outside);
        lone.single = single;
    }

    /// A packing of only the constraints with a side among `fast` (each a body of `members`, the trees it packs, in
    /// order): the fast bodies' own contacts, for their finer substeps (`multirate.rs`). Every other body of
    /// `members` touches a fast one; the rest of the world is left out, as no fast body touches it.
    pub(super) fn plan_fast(&self, members: &[usize], fast: &[bool]) -> Lone {
        let mut lone = Lone { index: vec![STILL; self.trees.len()], ..Lone::default() };
        for &t in members {
            if let (Some(slot), Ok(i)) = (lone.index.get_mut(t), u32::try_from(lone.trees.len())) {
                *slot = i;
            }
            lone.trees.push(t);
        }
        let is_fast = |r: Role| match r {
            Role::Lone(i) => usize::try_from(i).ok().and_then(|i| fast.get(i)).copied().unwrap_or(false),
            Role::Still(_) | Role::General => false,
        };
        let plan: Vec<(Side, Side, u32)> = self
            .contacts
            .pairs()
            .iter()
            .map(|pair| {
                let (ra, rb) = (self.role(pair.a, &lone), self.role(pair.b, &lone));
                let ours = (is_fast(ra) || is_fast(rb)) && packed(ra, rb).is_some();
                let count = if ours { runs(self.contacts.points_of(pair)).count() } else { 0 };
                (Side::from(ra), Side::from(rb), u32::try_from(count).unwrap_or(u32::MAX))
            })
            .collect();
        let mut heads = Vec::new();
        self.write_heads(&lone, &plan, &mut heads);
        lone.colour(&heads, self.contacts.point_count());
        lone.heads = heads;
        lone.plan = plan;
        lone.planned = true;
        lone
    }

    fn looped_trees(&self) -> Vec<bool> {
        let mut looped = vec![false; self.trees.len()];
        for j in self.loop_joints() {
            for b in [j.parent, j.child] {
                if let Some(Place::Link { tree, .. }) = self.bodies.get(b).map(|e| e.place)
                    && let Some(slot) = looped.get_mut(tree)
                {
                    *slot = true;
                }
            }
        }
        looped
    }

    /// Splits ropes between simple 2-body point-to-point lone/still ropes (packed) and general-solver ropes, and marks
    /// the packed bodies a general rope holds (`Lone::tied`).
    fn plan_ropes(&self, lone: &mut Lone) {
        lone.ropes.clear();
        lone.general_ropes.clear();
        lone.tied.clear();
        lone.tied.resize(lone.trees.len(), false);
        for (ri, r) in self.ropes.iter().enumerate() {
            let role_of = |body: usize| match self.role(body, lone) {
                Role::Lone(i) => Some((i, Pose::IDENTITY)),
                Role::Still(p) => Some((STILL, p)),
                Role::General => None,
            };
            if let Some(packed) = super::ropes::LoneRope::try_pack(ri, r, role_of) {
                lone.ropes.push(packed);
            } else {
                lone.general_ropes.push(ri);
                for body in r.nodes.iter().map(|n| n.body) {
                    if let Role::Lone(i) = self.role(body, lone)
                        && let Ok(i) = usize::try_from(i)
                    {
                        lone.shared.push(i);
                        if let Some(slot) = lone.tied.get_mut(i) {
                            *slot = true;
                        }
                    }
                }
            }
        }
    }

    /// Shares the packed bodies that a loop joint or an external row acts on: their rows are the general solver's, on whichever
    /// bodies they act.
    fn plan_joined(&self, lone: &mut Lone) {
        let loops = lone.roster.loops.iter().filter_map(|&ji| self.joints.get(ji)).flat_map(|j| [j.parent, j.child]);
        let bodies = loops.chain(lone.roster.on_bodies.iter().copied());
        let packed = bodies.filter_map(|body| match self.role(body, lone) {
            Role::Lone(i) => usize::try_from(i).ok(),
            _ => None,
        });
        let packed: Vec<usize> = packed.collect();
        lone.shared.extend(packed);
    }

    /// The packed constraints in pair order, written on the thread pool, each chunk of pairs into its own run.
    fn write_heads(&self, lone: &Lone, plan: &[(Side, Side, u32)], heads: &mut Vec<Head>) {
        let count = |p: &(Side, Side, u32)| usize::try_from(p.2).unwrap_or(0);
        let pairs = self.contacts.pairs();
        heads.resize(plan.iter().map(count).sum(), Head::default());
        let mut jobs = Vec::with_capacity(plan.len().div_ceil(PAIR_CHUNK));
        let mut rest = heads.as_mut_slice();
        for (ci, chunk) in plan.chunks(PAIR_CHUNK).enumerate() {
            let (dst, tail) = core::mem::take(&mut rest).split_at_mut(chunk.iter().map(count).sum());
            rest = tail;
            jobs.push((ci * PAIR_CHUNK, chunk, dst));
        }
        let contacts = &self.contacts;
        let world: &Self = self;
        jobs.into_par_iter().for_each(|(start, chunk, dst)| {
            let mut out = dst.iter_mut();
            for (pair, &(sa, sb, n)) in pairs.get(start..).unwrap_or(&[]).iter().zip(chunk) {
                if n == 0 {
                    continue;
                }
                // A still side's pose, looked up again.
                let role = |side: Side, body: usize| match side {
                    Side::Still => world.role(body, lone),
                    Side::Lone(i) => Role::Lone(i),
                    Side::General => Role::General,
                };
                let Some((a, b, still)) = packed(role(sa, pair.a), role(sb, pair.b)) else { continue };
                let points = contacts.points_of(pair);
                let friction = points.first().map_or(0.0, |p| p.friction);
                let id = |body: usize| u32::try_from(body).unwrap_or(STILL);
                let bodies = [id(pair.a), id(pair.b)];
                for ((k, count, n), slot) in runs(points).zip(&mut out) {
                    *slot = Head { a, b, bodies, still, first: pair.start() + k, count, friction, n };
                }
            }
        });
    }
}

impl Lone {
    /// Forgets which of the world's `trees` was solved where.
    fn empty(&mut self, trees: usize) {
        self.index.clear();
        self.index.resize(trees, STILL);
        self.trees.clear();
        self.general_trees.clear();
        self.is_general.clear();
        self.is_general.resize(trees, false);
        self.shared.clear();
    }

    /// Greedy colouring: each constraint takes the lowest colour neither of its bodies has yet, so no colour has
    /// two constraints on one body and a colour's constraints can be solved at once (Catto, "Solver2D", 2024, and
    /// Box2D v3's graph colouring). Constraints are then grouped by colour, keeping their order within it. It runs
    /// in order on one thread, so the colours never depend on the thread count.
    fn colour(&mut self, heads: &[Head], points: usize) {
        // A pile at rest has the same constraints step after step: they keep their colours and places, and only
        // their heads are written again.
        let key = |h: &Head| (h.a, h.b, h.first, h.count);
        let same = heads.len() == self.keys.len()
            && heads.par_iter().zip(&self.keys).with_min_len(PAIR_CHUNK).all(|(h, k)| key(h) == *k);
        if !same || self.slots.len() != points || self.first.len() != self.trees.len() {
            heads.par_iter().with_min_len(PAIR_CHUNK).map(key).collect_into_vec(&mut self.keys);
            self.layout(heads, points);
        }
        let layout = &self.layout;
        self.bundles
            .par_iter_mut()
            .zip(self.lanes.par_iter_mut())
            .zip(layout.par_iter())
            .with_min_len(64)
            .for_each(|((c, cold), lanes)| c.set_heads(cold, lanes.map(|i| i.and_then(|i| heads.get(i)))));
    }

    /// Colours the constraints and places them in bundles, and each contact point in its bundle's lane.
    fn layout(&mut self, heads: &[Head], points: usize) {
        let mut used = vec![0_u64; self.trees.len()];
        let mask = |used: &[u64], i: u32| usize::try_from(i).ok().and_then(|i| used.get(i)).copied().unwrap_or(0);
        let mut colour_of = Vec::with_capacity(heads.len());
        let mut counts = vec![0_usize; usize::try_from(COLOURS).unwrap_or(0) + 1];
        for c in heads {
            let taken = mask(&used, c.a) | mask(&used, c.b);
            let colour = (!taken).trailing_zeros().min(COLOURS);
            if colour < COLOURS {
                for i in [c.a, c.b] {
                    if let Some(m) = usize::try_from(i).ok().and_then(|i| used.get_mut(i)) {
                        *m |= 1_u64 << colour;
                    }
                }
            }
            let colour = usize::try_from(colour).unwrap_or(0);
            colour_of.push(colour);
            if let Some(n) = counts.get_mut(colour) {
                *n += 1;
            }
        }
        // A counting sort by colour, stable.
        let mut starts = Vec::with_capacity(counts.len());
        let mut at = 0;
        for &n in &counts {
            starts.push(at);
            at += n;
        }
        let mut order = vec![0_usize; heads.len()];
        let mut next = starts.clone();
        for (i, &colour) in colour_of.iter().enumerate() {
            if let Some(slot) = next.get_mut(colour) {
                if let Some(dst) = order.get_mut(*slot) {
                    *dst = i;
                }
                *slot += 1;
            }
        }
        // Each colour's constraints four to a bundle, its last bundle part empty; the overflow colour's one to a
        // bundle, as its constraints may share bodies and are solved one after another.
        let last = counts.len().saturating_sub(1);
        let last_sweeps = self.last_sweeps();
        let mut took = Vec::with_capacity(heads.len());
        heads.par_iter().with_min_len(PAIR_CHUNK).map(|h| swept(&last_sweeps, h.bodies)).collect_into_vec(&mut took);
        let mut lanes: Vec<[Option<usize>; LANES]> = Vec::new();
        self.colours.clear();
        for (colour, (&s, &n)) in starts.iter().zip(&counts).enumerate() {
            if n == 0 {
                continue;
            }
            let first = lanes.len();
            let width = if colour == last { 1 } else { LANES };
            // Within a colour the order changes no result (each constraint's lane is worked on alone, decisions
            // §97), so the constraints that took the most relaxing sweeps last step go first in each run of
            // `SORT_RUN`: they then share bundles, and a bundle sweeps until its slowest lane settles. Runs keep
            // the pile's order between them, so a block of bundles still holds bodies near one another.
            if colour != last
                && let Some(o) = order.get_mut(s..s + n)
            {
                for w in o.chunks_mut(SORT_RUN) {
                    w.sort_by_key(|&i| core::cmp::Reverse(took.get(i).copied().unwrap_or(0)));
                }
            }
            for chunk in order.get(s..s + n).unwrap_or(&[]).chunks(width) {
                let mut bundle = [None; LANES];
                for (slot, &i) in bundle.iter_mut().zip(chunk) {
                    *slot = Some(i);
                }
                lanes.push(bundle);
            }
            self.colours.push((first, lanes.len()));
        }
        self.overflow = counts.last().copied().unwrap_or(0) > 0;
        // The bundles are kept from step to step and only their heads written here: their points are all set by
        // `prepare`, and building them afresh wrote some 17 MB a step for a 10,000-box pile. On large growth, fill
        // in parallel so first-touch page faults spread across all cores.
        if lanes.len() > self.bundles.len() + 256 {
            self.bundles = (0..lanes.len()).into_par_iter().map(|_| Bundle::EMPTY).collect();
        } else {
            self.bundles.resize(lanes.len(), Bundle::EMPTY);
        }
        self.lanes.resize(lanes.len(), Lanes::default());
        // Each contact point's bundle, lane and place in it, for keeping the impulses.
        self.slots.clear();
        self.slots.resize(points, STILL);
        for (ci, lanes) in lanes.iter().enumerate() {
            for (lane, i) in lanes.iter().enumerate() {
                let Some(h) = i.and_then(|i| heads.get(i)) else { continue };
                for k in 0..h.count.min(MAX_POINTS) {
                    let slot = u32::try_from((ci * LANES + lane) * MAX_POINTS + k);
                    if let (Some(dst), Ok(v)) = (self.slots.get_mut(h.first + k), slot) {
                        *dst = v;
                    }
                }
            }
        }
        self.ends(heads, &lanes);
        self.layout = lanes;
    }

    /// How many relaxing sweeps each placed constraint took last, by its two bodies, sorted by them (the largest
    /// where a pair has more than one constraint).
    fn last_sweeps(&self) -> Vec<([u32; 2], u8)> {
        let mut took = Vec::with_capacity(self.layout.len() * LANES);
        for ((placed, lanes), bundle) in self.layout.iter().zip(&self.lanes).zip(&self.bundles) {
            for ((i, bodies), &n) in placed.iter().zip(&lanes.bodies).zip(&bundle.sweeps) {
                if i.is_some() {
                    took.push((*bodies, n));
                }
            }
        }
        took.par_sort_unstable_by_key(|&(bodies, n)| (bodies, core::cmp::Reverse(n)));
        took.dedup_by_key(|&mut (bodies, _)| bodies);
        took
    }

    /// Each packed body's first and last constraint in solving order (colour by colour, the overflow's in order),
    /// and the bodies in none.
    fn ends(&mut self, heads: &[Head], lanes: &[[Option<usize>; LANES]]) {
        let n = self.trees.len();
        self.first.clear();
        self.first.resize(n, STILL);
        self.last.clear();
        self.last.resize(n, STILL);
        for (ci, bundle) in lanes.iter().enumerate() {
            for (lane, i) in bundle.iter().enumerate() {
                let (Some(h), Ok(slot)) = (i.and_then(|i| heads.get(i)), u32::try_from(ci * LANES + lane)) else {
                    continue;
                };
                for body in [h.a, h.b] {
                    let Some(i) = (body != STILL).then(|| usize::try_from(body).ok()).flatten() else { continue };
                    if let Some(f) = self.first.get_mut(i)
                        && *f == STILL
                    {
                        *f = slot;
                    }
                    if let Some(l) = self.last.get_mut(i) {
                        *l = slot;
                    }
                }
            }
        }
        self.find_loose();
    }

    /// The packed bodies in no constraint and no heap.
    fn find_loose(&mut self) {
        let n = self.trees.len();
        self.loose = (0..n)
            .filter(|&i| self.first.get(i) == Some(&STILL) && !self.single.takes(i))
            .filter_map(|i| u32::try_from(i).ok())
            .collect();
    }
}

/// How many relaxing sweeps the constraint between `bodies` took last ([`Lone::last_sweeps`]), or none.
fn swept(took: &[([u32; 2], u8)], bodies: [u32; 2]) -> u8 {
    took.binary_search_by_key(&bodies, |&(b, _)| b).ok().and_then(|i| took.get(i)).map_or(0, |&(_, n)| n)
}
