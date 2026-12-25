//! Loose bodies' contacts in single precision, eight at a time (`docs/design/loose-contacts.md`, decisions §1610 and §1611).
//!
//! A heap of loose bodies, none of them joined, roped, welded, or touching anything that is, is solved here in place of the packed solver's own passes
//! (`lone/solve.rs`), if it has [`HEAP`] bodies or more. Those passes solve each contact to its end in 64 bits, up to 32 sweeps of it, on as few substeps as a
//! step can do with, which is exact for a few bodies and not for many. Here a step is always [`RATE`] substeps a second or finer with contacts of
//! [`HERTZ`], and each contact gets a plain sweep in 32 bits in each of [`PASSES`] passes a substep: what is wrong in a heap is mostly what its contacts have not yet told one another, and only
//! another substep tells them (Macklin et al., "Small steps in physics simulation", SCA 2019; Catto, "Solver2D", 2024). At equal error that is 20 to 80 times less
//! work on a large pile. Nothing outside a heap reaches it within a step, so the rest of the world takes its own substeps, whatever they are.
//!
//! **What keeps 32 bits enough.** Nothing the sweeps read is a place in the world (`bundle.rs`, `body.rs`). The bodies' poses, their free motion (exact, over the whole
//! step), and the rows are found in 64 bits as the step begins, and the step's end is written in 64 bits, with what rounding did to the free motion taken out.
//!
//! **The same bits on any number of threads.** The constraints keep the packed solver's colours, no two of a colour on one body, and a colour's order changes nothing. No
//! multiply is fused with an add, so a processor's kind changes nothing either.
//!
//! **On threads.** A pass over a pile larger than a core's cache is a wait for memory. Each colour is cut into blocks, and a thread takes the same share of a colour's
//! blocks in every pass, then what others have left ([`Shares`]), so that a block is still in the cache of the core that last had it.

use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};
use std::sync::{Mutex, PoisonError};

use kn_body::profile::phase;
use kn_contact::{ContactPoint, Mean};
use rayon::prelude::*;

mod body;
mod bundle;
mod eight;

use super::STILL;
use super::bundle::Head;
use super::state::{BodyMass, BodyState};
use super::substep::Lone;
use crate::Scene;
use crate::held::persisted;
use crate::rows::CONTACT_DAMPING;
use crate::solve::Soft;
use body::{Body, Free};
use bundle::{Bundle, Pass, Step};
use eight::{LANES, near};

/// Substeps a second, at least.
pub const RATE: f64 = 960.0;
/// The contacts' frequency, Hz, at least: an eighth of the substeps' rate, as [`crate::Settings::contact_hertz`] advises.
pub const HERTZ: f64 = 120.0;
/// Passes over the contacts each substep takes, each with one sweep a contact. One lets a pile of 6,000 sink twice as far, and a third gains nothing
/// (`docs/decisions.md` §1611).
const PASSES: usize = 2;
/// The fewest bodies a heap is solved here with. A block on a slope, a few crates, or a ball on a dented sheet that it touches in twenty places keep the packed solver's
/// exact solve, which on so few costs next to nothing; from four on, what stands stands better here (§1611).
const HEAP: usize = 4;
/// Points in the smaller bundles, and in the larger: a manifold has at most eight (`kn-contact`).
const FEW: usize = 4;
const MANY: usize = 8;
/// Bundles a block: a thread's bite of a colour.
const BLOCK: usize = 8;
/// Bodies a block.
const BODIES: usize = 128;
/// Below this many bundles a step stays on the calling thread.
const PARALLEL: usize = 32;
/// Bundles, or points, a task takes at least when they are made or read back.
const TASK: usize = 16;
/// Colours tried before a constraint goes to the overflow, which is solved in order on one thread.
const COLOURS: u32 = 48;
/// Spins before a waiting thread yields its core.
const SPINS: u32 = 4_000;

/// The contacts of up to `N` points, colour by colour.
#[derive(Debug, Default)]
struct Set<const N: usize> {
    bundles: Vec<Bundle<N>>,
    /// Each colour's range in `bundles`.
    colours: Vec<(usize, usize)>,
}

/// The heaps solved here, and their storage, kept from step to step.
#[derive(Debug, Default)]
pub(crate) struct Single {
    /// The heaps' constraints in pair order, their sides numbered as the packed bodies are.
    heads: Vec<Head>,
    /// Each one's bodies and points as last laid out.
    keys: Vec<(u32, u32, usize, usize)>,
    /// The heaps' bodies, by packed number, and each packed body's place among them, one more, or 0 for one in no heap.
    bodies: Vec<u32>,
    place: Vec<u32>,
    few: Set<FEW>,
    many: Set<MANY>,
    /// Whether the last colour is the overflow, solved in order on one thread.
    overflow: bool,
    /// Each contact point's place: its bundle, lane and number in it, times two, and one more in the larger bundles ([`STILL`] for none).
    slots: Vec<u32>,
}

/// One stage of a substep.
#[derive(Clone, Copy)]
enum Stage {
    Free,
    Warm(usize),
    /// Half of it, and half of the next step's, given as this one ends: see [`Work::stages`].
    Half(usize),
    Lead(usize),
    Push(usize),
    Place,
    Relax(usize),
}

impl<const N: usize> Set<N> {
    /// Lays out the constraints of `keep`'s sizes, `colours`' each: eight to a bundle, the overflow's (the last, if `overflow`) one to a bundle, as they may share bodies.
    fn lay(&mut self, colours: &[Vec<u32>], overflow: bool, keep: impl Fn(u32) -> bool) {
        self.colours.clear();
        let mut groups: Vec<[u32; LANES]> = Vec::new();
        for (c, colour) in colours.iter().enumerate() {
            let width = if overflow && c + 1 == colours.len() { 1 } else { LANES };
            let at = groups.len();
            let mine: Vec<u32> = colour.iter().copied().filter(|&i| keep(i)).collect();
            groups.extend(mine.chunks(width).map(|chunk| {
                let mut group = [STILL; LANES];
                group.iter_mut().zip(chunk).for_each(|(g, &i)| *g = i);
                group
            }));
            self.colours.push((at, groups.len()));
        }
        self.bundles.resize(groups.len(), Bundle::EMPTY);
        self.bundles.iter_mut().zip(groups).for_each(|(b, g)| b.heads = g);
    }

    /// Writes where each of its points is into `slots`.
    fn slots(&self, heads: &[Head], larger: bool, slots: &mut [u32]) {
        for (i, b) in self.bundles.iter().enumerate() {
            for (lane, &head) in b.heads.iter().enumerate() {
                let Some(h) = usize::try_from(head).ok().and_then(|i| heads.get(i)) else { continue };
                for (k, slot) in slots.iter_mut().skip(h.first).take(h.count.min(N)).enumerate() {
                    let place = ((i * LANES + lane) * MANY + k) * 2 + usize::from(larger);
                    *slot = u32::try_from(place).unwrap_or(STILL);
                }
            }
        }
    }

    /// Cut into blocks, each behind a lock its one thread at a time takes for nothing: which colour's each is, by `block` bundles.
    fn cut(&mut self, whole: Option<usize>) -> Cut<'_, N> {
        let (mut blocks, mut colours) = (Vec::new(), Vec::new());
        let mut rest = self.bundles.as_mut_slice();
        for (c, &(s, e)) in self.colours.iter().enumerate() {
            let n = (e - s).min(rest.len());
            let (mine, tail) = core::mem::take(&mut rest).split_at_mut(n);
            rest = tail;
            let from = blocks.len();
            let size = if whole == Some(c) { mine.len().max(1) } else { BLOCK };
            blocks.extend(mine.chunks_mut(size).map(Mutex::new));
            colours.push((from, blocks.len()));
        }
        Cut { blocks, colours }
    }
}

/// A set's bundles in blocks, and each colour's range of them.
struct Cut<'a, const N: usize> {
    blocks: Vec<Mutex<&'a mut [Bundle<N>]>>,
    colours: Vec<(usize, usize)>,
}

impl<const N: usize> Cut<'_, N> {
    fn count(&self, c: usize) -> usize {
        self.colours.get(c).map_or(0, |(s, e)| e - s)
    }

    /// Runs block `i` of colour `c`.
    fn work(&self, c: usize, i: usize, stage: Stage, bodies: &[Body], pass: &Pass) {
        let Some(block) = self.colours.get(c).and_then(|(s, _)| self.blocks.get(s + i)) else { return };
        for b in block.lock().unwrap_or_else(PoisonError::into_inner).iter_mut() {
            match stage {
                Stage::Warm(_) => b.warm(bodies),
                Stage::Half(_) => b.begin(bodies),
                Stage::Lead(_) => b.lead(bodies),
                Stage::Push(_) => b.push(bodies, pass),
                Stage::Relax(_) => b.relax(bodies, pass),
                Stage::Free | Stage::Place => {}
            }
        }
    }
}

/// The step's work, cut up.
struct Work<'a> {
    few: Cut<'a, FEW>,
    many: Cut<'a, MANY>,
    /// Colours whose blocks may not run at once: the overflow.
    whole: Option<usize>,
    bodies: &'a [Body],
    free: &'a [Free],
    pass: Pass,
    h: f32,
}

impl Work<'_> {
    fn count(&self, stage: Stage) -> usize {
        match stage {
            Stage::Free | Stage::Place => self.free.len().div_ceil(BODIES),
            Stage::Warm(c) | Stage::Half(c) | Stage::Lead(c) | Stage::Push(c) | Stage::Relax(c)
                if self.whole == Some(c) =>
            {
                usize::from(self.few.count(c) + self.many.count(c) > 0)
            }
            Stage::Warm(c) | Stage::Half(c) | Stage::Lead(c) | Stage::Push(c) | Stage::Relax(c) => {
                self.few.count(c) + self.many.count(c)
            }
        }
    }

    fn run(&self, stage: Stage, i: usize) {
        match stage {
            Stage::Free | Stage::Place => {
                let span = i * BODIES..((i + 1) * BODIES).min(self.free.len());
                // Body 0 is what never moves.
                let bodies = self.bodies.get(span.start + 1..span.end + 1).unwrap_or(&[]);
                for (b, f) in bodies.iter().zip(self.free.get(span).unwrap_or(&[])) {
                    if matches!(stage, Stage::Free) { b.free(f) } else { b.place(f, self.h) }
                }
            }
            Stage::Warm(c) | Stage::Half(c) | Stage::Lead(c) | Stage::Push(c) | Stage::Relax(c) => {
                let few = self.few.count(c);
                if self.whole == Some(c) {
                    (0..few).for_each(|i| self.few.work(c, i, stage, self.bodies, &self.pass));
                    (0..self.many.count(c)).for_each(|i| self.many.work(c, i, stage, self.bodies, &self.pass));
                } else if i < few {
                    self.few.work(c, i, stage, self.bodies, &self.pass);
                } else {
                    self.many.work(c, i - few, stage, self.bodies, &self.pass);
                }
            }
        }
    }

    /// The stages of `n` substeps, in order.
    ///
    /// Within the step the bodies go at the middle of each substep's speeds, by which they move: what rests has none there, and each substep's load is its
    /// weight. A speed as the step begins or ends is half a substep's fall from that, so half a load is given with it: the last substep's at the end, and the
    /// other half as the next step begins. Given whole there, a load at rest stood at 1.5 weights and 0.5 by turns, which walked towers of cards off their
    /// feet (`docs/decisions.md` §1611). What overlaps were pushed out by is no speed of the bodies' either, and is stopped with it, once a step.
    fn stages(&self, n: usize) -> Vec<Stage> {
        let colours = || 0..self.few.colours.len();
        let one = |i: usize| {
            core::iter::once(Stage::Free)
                .chain(colours().map(move |c| if i == 0 { Stage::Half(c) } else { Stage::Warm(c) }))
                .chain((0..PASSES).flat_map(move |_| colours().map(Stage::Push)))
                .chain(core::iter::once(Stage::Place))
                .chain(colours().filter(move |_| i + 1 == n).map(Stage::Lead))
                .chain(colours().filter(move |_| i + 1 == n).map(Stage::Relax))
        };
        (0..n).flat_map(one).filter(|&s| self.count(s) > 0).collect()
    }

    /// Runs them, each after the one before it.
    fn go(&self, n: usize) {
        let stages = self.stages(n);
        if rayon::current_num_threads() < 2 || self.few.blocks.len() + self.many.blocks.len() < PARALLEL / BLOCK {
            for &s in &stages {
                (0..self.count(s)).for_each(|i| self.run(s, i));
            }
            return;
        }
        let shares = Shares::new(self, &stages);
        rayon::broadcast(|w| {
            for (k, &s) in stages.iter().enumerate() {
                shares.take(k, (w.index(), w.num_threads()), |i| self.run(s, i));
            }
        });
    }
}

/// Who takes which block of a stage.
struct Shares {
    /// Which stage last had each block (one more than its number), the bodies' blocks first and then each colour's.
    had: Vec<AtomicU32>,
    /// Each stage's first block there, its number of blocks, and how many of them are done.
    stages: Vec<(usize, usize, Done)>,
}

/// A count on a cache line of its own.
#[repr(align(128))]
#[derive(Default)]
struct Done(AtomicUsize);

impl Shares {
    fn new(work: &Work<'_>, stages: &[Stage]) -> Self {
        let mut at = work.free.len().div_ceil(BODIES);
        let first: Vec<usize> = (0..work.few.colours.len())
            .map(|c| {
                let from = at;
                at += work.count(Stage::Warm(c));
                from
            })
            .collect();
        let of = |s: Stage| match s {
            Stage::Free | Stage::Place => 0,
            Stage::Warm(c) | Stage::Half(c) | Stage::Lead(c) | Stage::Push(c) | Stage::Relax(c) => {
                first.get(c).copied().unwrap_or(0)
            }
        };
        Self {
            had: (0..at).map(|_| AtomicU32::new(0)).collect(),
            stages: stages.iter().map(|&s| (of(s), work.count(s), Done::default())).collect(),
        }
    }

    /// Runs `work` on this thread's share of stage `k`'s blocks and on any left, and returns once all of them are done.
    fn take(&self, k: usize, (me, threads): (usize, usize), work: impl Fn(usize)) {
        let Some((first, n, done)) = self.stages.get(k) else { return };
        let (n, now) = (*n, u32::try_from(k + 1).unwrap_or(u32::MAX));
        let home = me * n / threads.max(1);
        let mut mine = 0;
        for i in (home..n).chain(0..home) {
            let Some(had) = self.had.get(first + i) else { continue };
            // What one thread wrote in a stage is seen by the next through the stage's count, not through this.
            if had.load(Ordering::Relaxed) < now && had.fetch_max(now, Ordering::Relaxed) < now {
                work(i);
                mine += 1;
            }
        }
        if mine > 0 {
            done.0.fetch_add(mine, Ordering::Release);
        }
        let mut spins = 0;
        while done.0.load(Ordering::Acquire) < n {
            if spins < SPINS {
                core::hint::spin_loop();
                spins += 1;
            } else {
                std::thread::yield_now();
            }
        }
    }
}

impl Single {
    /// Whether packed body `i` is in a heap solved here.
    #[inline]
    pub(crate) fn takes(&self, i: usize) -> bool {
        self.place.get(i).is_some_and(|&p| p != 0)
    }

    /// Takes the constraints of the loose heaps of [`HEAP`] bodies or more out of `heads`, the packed bodies numbering `bodies`, and leaves the others in order. A heap with a
    /// body `barred`, or a constraint `outside` with a still thing that is more than still, is not loose.
    pub(super) fn choose(
        &mut self,
        heads: &mut Vec<Head>,
        (bodies, points): (usize, usize),
        barred: impl Fn(usize) -> bool,
        outside: impl Fn(&Head) -> bool,
    ) {
        self.heads.clear();
        self.bodies.clear();
        self.place.clear();
        self.place.resize(bodies, 0);
        if bodies < HEAP {
            return;
        }
        let mut heaps = Heaps::new(bodies);
        for h in heads.iter() {
            heaps.join(h);
        }
        heaps.weigh(heads, barred, outside);
        if !heaps.any() {
            return;
        }
        let taken = |h: &Head| heaps.takes(h);
        self.heads.extend(heads.iter().filter(|h| taken(h)).copied());
        heads.retain(|h| !taken(h));
        for (i, place) in self.place.iter_mut().enumerate() {
            if heaps.takes_body(i)
                && let Ok(i) = u32::try_from(i)
            {
                self.bodies.push(i);
                *place = u32::try_from(self.bodies.len()).unwrap_or(0);
            }
        }
        self.colour(points);
    }

    /// Colours the constraints, each the lowest colour neither of its bodies has, in order on one thread, so that the colours never depend on the number of threads
    /// (`Lone::colour`), and lays them out: again only where they are not those of the step before.
    fn colour(&mut self, points: usize) {
        let key = |h: &Head| (h.a, h.b, h.first, h.count);
        let same = self.heads.len() == self.keys.len() && self.heads.iter().zip(&self.keys).all(|(h, k)| key(h) == *k);
        if same && self.slots.len() == points {
            return;
        }
        self.keys.clear();
        self.keys.extend(self.heads.iter().map(key));
        let most = usize::try_from(COLOURS).unwrap_or(0);
        let mut used = vec![0_u64; self.place.len()];
        let mut colours: Vec<Vec<u32>> = vec![Vec::new(); most + 1];
        for (i, h) in (0..).zip(&self.heads) {
            let sides = [h.a, h.b].map(|s| usize::try_from(s).unwrap_or(usize::MAX));
            let taken = sides.iter().filter_map(|&s| used.get(s)).fold(0, |all, u| all | u);
            let colour = (!taken).trailing_zeros().min(COLOURS);
            if colour < COLOURS {
                for s in sides {
                    used.get_mut(s).into_iter().for_each(|u| *u |= 1 << colour);
                }
            }
            usize::try_from(colour).ok().and_then(|c| colours.get_mut(c)).into_iter().for_each(|c| c.push(i));
        }
        self.overflow = colours.last().is_some_and(|c| !c.is_empty());
        colours.retain(|c| !c.is_empty());
        let small = |i: u32| usize::try_from(i).ok().and_then(|i| self.heads.get(i)).is_some_and(|h| h.count <= FEW);
        self.few.lay(&colours, self.overflow, small);
        self.many.lay(&colours, self.overflow, |i| !small(i));
        self.slots.clear();
        self.slots.resize(points, STILL);
        self.few.slots(&self.heads, false, &mut self.slots);
        self.many.slots(&self.heads, true, &mut self.slots);
    }

    /// Gives the contact points the last substep's impulses, as those of a substep `by` times as long, and their mean force over the round of `time` s, a `share`
    /// of the step. What the substep before carried too is a force and grows with `by`, and a blow's is the momentum it stopped and does not
    /// (`kn_contact::ContactPoint::blow`, §1100).
    fn keep(&self, points: &mut [ContactPoint], by: f64, (time, first, share): (f64, bool, f64)) {
        points.par_iter_mut().zip(&self.slots).with_min_len(TASK * LANES).for_each(|(p, &slot)| {
            let Some(slot) = (slot != STILL).then(|| usize::try_from(slot).ok()).flatten() else { return };
            let (larger, place) = (slot % 2 == 1, slot / 2);
            let (bundle, lane, k) = (place / (LANES * MANY), place / MANY % LANES, place % MANY);
            let found = if larger {
                self.many.bundles.get(bundle).and_then(|b| b.given(lane, k))
            } else {
                self.few.bundles.get(bundle).and_then(|b| b.given(lane, k))
            };
            if let Some(g) = found {
                let steady = persisted(g.push * g.before, g.push * g.push);
                let blow = 1.0 - steady;
                let by = by * steady + blow;
                (p.lambda_n, p.lambda_t, p.blow) = (g.push * by, g.grip.map(|t| t * by), blow / by);
                let so_far = if first { [0.0; 3] } else { p.mean.get().unwrap_or_default() };
                let mut mean = g.all.map(|all| all / time * share);
                mean.iter_mut().zip(so_far).for_each(|(m, s)| *m += s);
                p.mean = Mean::new(mean);
            }
        });
    }
}

/// The packed bodies by what they touch: each heap known by its first body.
struct Heaps {
    parent: Vec<usize>,
    /// Each heap's bodies, by its first; 0 for one that is not loose, or too small.
    size: Vec<usize>,
}

impl Heaps {
    fn new(bodies: usize) -> Self {
        Self { parent: (0..bodies).collect(), size: vec![0; bodies] }
    }

    /// The heap of body `i`, its path halved as it is walked (Tarjan and van Leeuwen, "Worst-case analysis of set union algorithms", *JACM* 31, 1984).
    fn find(&mut self, mut i: usize) -> usize {
        while let Some(&p) = self.parent.get(i)
            && p != i
        {
            let up = self.parent.get(p).copied().unwrap_or(p);
            self.parent.get_mut(i).into_iter().for_each(|x| *x = up);
            i = up;
        }
        i
    }

    fn join(&mut self, h: &Head) {
        if let (Some(a), Some(b)) = (number(h.a), number(h.b)) {
            let (a, b) = (self.find(a), self.find(b));
            let (first, other) = (a.min(b), a.max(b));
            self.parent.get_mut(other).into_iter().for_each(|x| *x = first);
        }
    }

    /// Counts each heap's bodies, and strikes out those that are not loose or are small.
    fn weigh(&mut self, heads: &[Head], barred: impl Fn(usize) -> bool, outside: impl Fn(&Head) -> bool) {
        for i in 0..self.parent.len() {
            let root = self.find(i);
            self.parent.get_mut(i).into_iter().for_each(|x| *x = root);
        }
        let mut struck = vec![false; self.parent.len()];
        for (i, &root) in self.parent.iter().enumerate() {
            self.size.get_mut(root).into_iter().for_each(|n| *n += 1);
            if barred(i) {
                struck.get_mut(root).into_iter().for_each(|s| *s = true);
            }
        }
        for h in heads {
            let Some(root) = number(h.a).or_else(|| number(h.b)).and_then(|i| self.parent.get(i).copied()) else {
                continue;
            };
            if outside(h) {
                struck.get_mut(root).into_iter().for_each(|s| *s = true);
            }
        }
        for (n, struck) in self.size.iter_mut().zip(struck) {
            if struck || *n < HEAP {
                *n = 0;
            }
        }
    }

    fn any(&self) -> bool {
        self.size.iter().any(|&n| n > 0)
    }

    fn takes_body(&self, i: usize) -> bool {
        self.parent.get(i).and_then(|&root| self.size.get(root)).is_some_and(|&n| n > 0)
    }

    fn takes(&self, h: &Head) -> bool {
        number(h.a).or_else(|| number(h.b)).is_some_and(|i| self.takes_body(i))
    }
}

/// A side's packed body, if it has one.
fn number(side: u32) -> Option<usize> {
    if side == STILL { None } else { usize::try_from(side).ok() }
}

impl Lone {
    /// Whether tree `t` is a body of a heap solved in single precision, on substeps of its own.
    #[must_use]
    pub fn is_heaped(&self, t: usize) -> bool {
        self.index.get(t).and_then(|&i| number(i)).is_some_and(|i| self.single.takes(i))
    }

    /// Whether there is any such heap.
    #[must_use]
    pub fn any_heaps(&self) -> bool {
        !self.single.heads.is_empty()
    }
}

impl Scene<'_> {
    /// Takes the loose heaps over the step in `rounds` of `substeps` each, the rows made afresh in each round, with contacts of `hertz`. Their points' impulses are read
    /// and left as those of a substep of length `kept`, whatever these are.
    pub fn lone_heaps(&mut self, (rounds, substeps): (usize, usize), hertz: f64, kept: f64) {
        let count = |n: usize| f64::from(u32::try_from(n).unwrap_or(1));
        let n = count(substeps);
        let h = self.settings.step.value() / (count(rounds) * n);
        let pass = Pass::new(h, Soft::new(hertz, CONTACT_DAMPING, h));
        let g = self.settings.gravity;
        let mut single = core::mem::take(&mut self.lone.single);
        let colours = single.few.colours.len();
        let whole = single.overflow.then(|| colours.saturating_sub(1));
        for round in 0..rounds {
            let lone = &*self.lone;
            let found = single.bodies.par_iter().with_min_len(BODIES);
            let sides = found.filter_map(|&i| number(i).and_then(|i| Some((lone.mass.get(i)?, lone.state.get(i)?))));
            let sides: Vec<_> = sides.collect();
            let (bodies, free) = phase("single.gather", || {
                let one = |&(m, s): &(&BodyMass, &BodyState)| {
                    m.integrate(s, g, h * n, true);
                    let (b, f) = Body::new(m, s, n);
                    (b, f.over(h))
                };
                let (mut bodies, mut free) = (Vec::new(), Vec::new());
                sides.par_iter().with_min_len(BODIES).map(one).unzip_into_vecs(&mut bodies, &mut free);
                bodies.insert(0, Body::still());
                (bodies, free)
            });
            phase("single.rows", || {
                let points = self.contacts.points();
                let (heads, place) = (&single.heads, &single.place);
                let step = Step { heads, place, sides: &sides, free: &free, points, h, kept: h / kept };
                single.few.bundles.par_iter_mut().with_min_len(TASK).for_each(|b| b.prepare(&step));
                single.many.bundles.par_iter_mut().with_min_len(TASK).for_each(|b| b.prepare(&step));
            });
            phase("single.solve", || {
                let (few, many) = (single.few.cut(whole), single.many.cut(whole));
                Work { few, many, whole, bodies: &bodies, free: &free, pass, h: near(h) }.go(substeps);
            });
            phase("single.finish", || {
                let ends = sides.par_iter().zip(&free).zip(bodies.get(1..).unwrap_or(&[]));
                ends.with_min_len(BODIES).for_each(|((&(m, s), f), b)| b.finish((m, s), f, (substeps, h)));
                single.keep(self.contacts.points_mut(), kept / h, (h * n, round == 0, 1.0 / count(rounds)));
            });
        }
        self.lone.single = single;
    }
}

#[cfg(test)]
mod tests;
