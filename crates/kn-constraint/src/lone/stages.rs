//! Stages: a run of the packed solver's passes handed to the thread pool at once.
//!
//! A parallel loop costs about 30 µs to start and finish on the owner's Mac, and a substep has some twenty passes
//! (each colour of the warm start and of the two sweeps); a step of a 10,000-box pile spent about
//! 3 ms only starting and joining them. Here one broadcast runs a whole sequence of stages on every thread (Box2D
//! v3's solver stages; Catto, "Solver2D", 2024): each stage's blocks are claimed in order from a shared counter by
//! whichever thread is free, and a block waits for the earlier blocks that touch the same bodies, bundles or ropes
//! ([`Order`]), not for the whole stage before it. A block's constraints are locked by the thread that claimed it, so
//! the claiming is safe, and every body sees its blocks in the stages' order, so the result never depends on the
//! number of threads or on which thread took which block.

use core::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, PoisonError};

use super::bundle::Bundle;
use super::order::Order;
use super::ropes::LoneRope;
use super::state::{BodyMass, BodyState};

/// Bundles (of four constraints) per block.
pub(crate) const BLOCK: usize = 16;
/// Bodies per block.
pub(crate) const BODY_BLOCK: usize = 256;
/// Below this many bundles a run stays on the calling thread: the broadcast would cost more than it saves.
const PARALLEL: usize = 64;
/// Blocks of a run's largest stage for each thread taking part.
const BLOCKS_A_THREAD: usize = 2;

/// One stage of a run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Stage {
    /// A colour's rows for the step (on its `first` substep) or anchors for the substep, from the substep's start
    /// poses, and its warm start: one pass, as they read nothing the warm start writes. With `free`, each body whose
    /// first constraint this is takes its free motion over the substep first (in place of a [`Stage::Free`]).
    Warm { colour: usize, first: bool, free: bool },
    /// A colour's soft Gauss-Seidel pass, biased or relaxing. With `place`, each body whose last constraint this is
    /// then takes its position (in place of a [`Stage::Integrate`] after the substep's last biased pass).
    Solve { colour: usize, bias: bool, place: bool },
    /// Every body's position: its free motion plus what the contacts changed.
    Integrate,
    /// Every body's free motion over the substep, from where the last left it.
    Free,
    /// The free motion and position of each body in no constraint, which nothing else moves.
    Loose,
    /// Prepare and warm-start packed simple 2-body ropes.
    RopeWarm { first: bool },
    /// Solve packed simple 2-body ropes.
    RopeSolve,
}

impl Stage {
    /// The stage's kind, for the profile.
    fn name(self) -> &'static str {
        match self {
            Self::Warm { first: true, .. } => "stage.prepare",
            Self::Warm { first: false, .. } => "stage.refresh",
            Self::Solve { bias: true, .. } => "stage.bias",
            Self::Solve { bias: false, .. } => "stage.relax",
            Self::Integrate => "stage.integrate",
            Self::Free => "stage.free",
            Self::Loose => "stage.loose",
            Self::RopeWarm { .. } => "stage.rope_warm",
            Self::RopeSolve => "stage.rope_solve",
        }
    }
}

/// What a stage's work reads.
pub(crate) struct Context<'a> {
    pub(crate) state: &'a [BodyState],
    /// The world's bodies, for a composite's riders' poses in their links.
    pub(crate) bodies: &'a [kn_body::BodyEntry],
    pub(crate) mass: &'a [BodyMass],
    pub(crate) lanes: &'a [super::bundle::Lanes],
    pub(crate) points: &'a [kn_contact::ContactPoint],
    pub(crate) ropes: &'a [kn_rope::Rope<usize>],
    /// Each packed body's first and last constraint in solving order (`bundle × LANES + lane`, or [`STILL`]), and
    /// the bodies in none.
    pub(crate) first: &'a [u32],
    pub(crate) last: &'a [u32],
    pub(crate) loose: &'a [u32],
    /// Whether each is held by something else ([`super::Lone::tethered`]).
    pub(crate) tethered: &'a [bool],
    /// The heaps solved apart, whose bodies nothing here moves.
    pub(crate) single: &'a super::single::Single,
    /// The substep, gravity, and the contacts' softness.
    pub(crate) h: f64,
    pub(crate) g: kn_math::DVec3,
    pub(crate) soft: crate::solve::Soft,
    /// The most sweeps the relaxing pass gives a constraint (`Settings::contact_sweeps`).
    pub(crate) sweeps: usize,
    /// The most sweeps the biased pass gives a constraint (`Settings::bias_sweeps`).
    pub(crate) bias_sweeps: usize,
    /// Constraints left unsettled at their last sweep, counted (a sum, the same in any order).
    pub(crate) unsettled: &'a AtomicU64,
}

/// The bundles cut into blocks, each colour's blocks together. The overflow colour (one constraint a bundle, as
/// its constraints may share bodies) is one block, solved in order.
pub(crate) struct Blocks<'a> {
    blocks: Vec<Mutex<&'a mut [Bundle]>>,
    /// Each block's first bundle's index.
    starts: Vec<usize>,
    /// The packed bodies each block's bundles touch: block `i`'s are `touched[reach[i]..reach[i + 1]]`.
    touched: Vec<usize>,
    reach: Vec<usize>,
    /// Each colour's range in `blocks`.
    colours: Vec<(usize, usize)>,
    /// Exact total bundle count across all colours.
    total_bundles: usize,
    /// Packed simple 2-body ropes, run in one deterministic pass on a single thread.
    lone_ropes: Mutex<&'a mut [LoneRope]>,
}

impl<'a> Blocks<'a> {
    /// `colours` are each colour's range of bundles, following one another from the start; the overflow colour,
    /// if any, is last.
    pub(crate) fn new(
        bundles: &'a mut [Bundle],
        colours: &[(usize, usize)],
        overflow: bool,
        lone_ropes: &'a mut [LoneRope],
    ) -> Self {
        let mut blocks = Vec::new();
        let mut ranges = Vec::new();
        let mut starts = Vec::new();
        let (mut touched, mut reach) = (Vec::new(), vec![0]);
        let mut at = 0;
        let total_bundles = bundles.len();
        let threads = rayon::current_num_threads();
        let fine = threads > 1 && (PARALLEL..1024).contains(&total_bundles);
        let mut rest = bundles;
        let last = colours.len().saturating_sub(1);
        for (k, &(s, e)) in colours.iter().enumerate() {
            let n = (e - s).min(rest.len());
            let (colour, tail) = core::mem::take(&mut rest).split_at_mut(n);
            rest = tail;
            let first = blocks.len();
            let size = if overflow && k == last {
                n.max(1)
            } else if fine {
                n.div_ceil(threads.saturating_mul(6).max(1)).clamp(1, BLOCK)
            } else {
                BLOCK
            };
            for chunk in colour.chunks_mut(size) {
                starts.push(at);
                at += chunk.len();
                for c in chunk.iter() {
                    touched.extend(
                        c.a.iter().chain(&c.b).filter(|&&i| i != super::STILL).filter_map(|&i| usize::try_from(i).ok()),
                    );
                }
                reach.push(touched.len());
                blocks.push(Mutex::new(chunk));
            }
            ranges.push((first, blocks.len()));
        }
        Self { blocks, starts, touched, reach, colours: ranges, total_bundles, lone_ropes: Mutex::new(lone_ropes) }
    }

    fn colour(&self, c: usize) -> (usize, usize) {
        self.colours.get(c).copied().unwrap_or((0, 0))
    }

    /// The number of blocks a stage has.
    fn count(&self, stage: Stage, bodies: usize, loose: usize) -> usize {
        match stage {
            Stage::Warm { colour, .. } | Stage::Solve { colour, .. } => {
                let (s, e) = self.colour(colour);
                e - s
            }
            Stage::Integrate | Stage::Free => bodies.div_ceil(BODY_BLOCK),
            Stage::Loose => loose.div_ceil(BODY_BLOCK),
            Stage::RopeWarm { .. } | Stage::RopeSolve => 1,
        }
    }

    /// Runs a block of a stage.
    fn work(&self, stage: Stage, block: usize, cx: &Context<'_>) {
        let colour = match stage {
            Stage::Integrate | Stage::Free => return bodies(stage, block, cx),
            Stage::Loose => return loose(block, cx),
            Stage::RopeWarm { first } => {
                let mut guard = self.lone_ropes.lock().unwrap_or_else(PoisonError::into_inner);
                for r in guard.iter_mut() {
                    r.prepare_and_warm(first, cx.h, (cx.mass, cx.state), (cx.bodies, cx.ropes));
                }
                return;
            }
            Stage::RopeSolve => {
                let mut guard = self.lone_ropes.lock().unwrap_or_else(PoisonError::into_inner);
                for r in guard.iter_mut() {
                    r.solve(cx.state);
                }
                return;
            }
            Stage::Warm { colour, .. } | Stage::Solve { colour, .. } => colour,
        };
        let index = self.colour(colour).0 + block;
        let Some(lock) = self.blocks.get(index) else { return };
        let start = self.starts.get(index).copied().unwrap_or(0);
        let mut guard = lock.lock().unwrap_or_else(PoisonError::into_inner);
        for (k, c) in guard.iter_mut().enumerate() {
            let at = start + k;
            match stage {
                Stage::Warm { first, free, .. } => {
                    if free {
                        each_body(c, at, cx.first, cx, |s, m| m.integrate(s, cx.g, cx.h, true));
                    }
                    let lanes = cx.lanes.get(at).copied().unwrap_or_default();
                    if first {
                        c.prepare(&lanes, (cx.mass, cx.bodies), cx.points, (cx.h, cx.soft));
                    } else {
                        c.refresh(&lanes, (cx.mass, cx.bodies), cx.points, (cx.h, cx.soft));
                    }
                    c.warm_start(cx.state);
                }
                Stage::Solve { bias, place, .. } => {
                    let cap = if bias { cx.bias_sweeps } else { cx.sweeps };
                    cx.unsettled.fetch_add(c.solve(cx.state, (cx.h, cap), bias, cx.soft), Ordering::Relaxed);
                    if place {
                        each_body(c, at, cx.last, cx, |s, m| place_body(s, m, cx.h));
                    }
                }
                Stage::Integrate | Stage::Free | Stage::Loose | Stage::RopeWarm { .. } | Stage::RopeSolve => {}
            }
        }
    }

    /// Calls `touch` with each thing block `block` of `stage` reads or changes, numbered for [`Order`]: the packed
    /// bodies first, then the colours' blocks (each block's own bundles), then the ropes, together.
    fn touches(&self, stage: Stage, block: usize, cx: &Context<'_>, touch: &mut dyn FnMut(usize)) {
        let bodies = cx.state.len();
        let span = |n: usize| (block * BODY_BLOCK)..((block + 1) * BODY_BLOCK).min(n);
        match stage {
            Stage::Warm { colour, .. } | Stage::Solve { colour, .. } => {
                let index = self.colour(colour).0 + block;
                touch(bodies + index);
                if let (Some(&s), Some(&e)) = (self.reach.get(index), self.reach.get(index + 1)) {
                    self.touched.get(s..e).unwrap_or(&[]).iter().for_each(|&i| touch(i));
                }
            }
            Stage::Integrate | Stage::Free => span(bodies).for_each(touch),
            Stage::Loose => {
                for &i in cx.loose.get(span(cx.loose.len())).unwrap_or(&[]) {
                    usize::try_from(i).into_iter().for_each(&mut *touch);
                }
            }
            Stage::RopeWarm { .. } | Stage::RopeSolve => {
                touch(bodies + self.blocks.len());
                for r in self.lone_ropes.lock().unwrap_or_else(PoisonError::into_inner).iter() {
                    for i in [r.a, r.b] {
                        if i != super::STILL {
                            usize::try_from(i).into_iter().for_each(&mut *touch);
                        }
                    }
                }
            }
        }
    }

    /// Runs the stages, every block of each, shared among the pool's threads in the stages' order ([`Order`]).
    pub(crate) fn run(&self, stages: &[Stage], cx: &Context<'_>) {
        let counts: Vec<usize> = stages.iter().map(|&s| self.count(s, cx.state.len(), cx.loose.len())).collect();
        if self.total_bundles < PARALLEL || rayon::current_num_threads() < 2 {
            for (&stage, &n) in stages.iter().zip(&counts) {
                for b in 0..n {
                    self.work(stage, b, cx);
                }
            }
            return;
        }
        let blocks: Vec<(Stage, usize)> =
            stages.iter().zip(&counts).flat_map(|(&s, &n)| (0..n).map(move |b| (s, b))).collect();
        let things = cx.state.len() + self.blocks.len() + 1;
        let order = kn_body::profile::phase("stage.order", || {
            Order::new(blocks.len(), things, |i, touch| {
                if let Some(&(stage, b)) = blocks.get(i) {
                    self.touches(stage, b, cx, touch);
                }
            })
        });
        let largest = counts.iter().copied().max().unwrap_or(0);
        let active = (largest / BLOCKS_A_THREAD).clamp(1, rayon::current_num_threads());
        order.run(active, |i| {
            if let Some(&(stage, b)) = blocks.get(i) {
                kn_body::profile::phase(stage.name(), || self.work(stage, b, cx));
            }
        });
    }
}

/// A block of every body's free motion ([`Stage::Free`]) or position ([`Stage::Integrate`]).
fn bodies(stage: Stage, block: usize, cx: &Context<'_>) {
    let start = block * BODY_BLOCK;
    let end = (start + BODY_BLOCK).min(cx.state.len());
    let (Some(state), Some(mass)) = (cx.state.get(start..end), cx.mass.get(start..end)) else { return };
    for (i, (s, m)) in (start..).zip(state.iter().zip(mass)).filter(|(i, _)| !cx.single.takes(*i)) {
        if stage == Stage::Free {
            m.integrate(s, cx.g, cx.h, super::is_held(i, cx.first, cx.tethered));
        } else {
            place_body(s, m, cx.h);
        }
    }
}

/// A block of the bodies in no constraint: their free motion, which is all that moves them, then their position.
fn loose(block: usize, cx: &Context<'_>) {
    let start = block * BODY_BLOCK;
    let end = (start + BODY_BLOCK).min(cx.loose.len());
    for &i in cx.loose.get(start..end).unwrap_or(&[]) {
        let Ok(i) = usize::try_from(i) else { continue };
        if let (Some(s), Some(m)) = (cx.state.get(i), cx.mass.get(i)) {
            m.integrate(s, cx.g, cx.h, false);
            place_body(s, m, cx.h);
        }
    }
}

/// A body's displacement and turn over the substep, from its velocities at the substep's end.
pub(super) fn place_body(s: &BodyState, m: &BodyMass, h: f64) {
    let (dp, dth) = m.displacement(s.v.get(), s.w.get(), h);
    s.dp.set(dp);
    s.dth.set(dth);
}

/// Runs `f` on each body of bundle `at` whose constraint in `slots` (its first or its last) is this bundle's lane.
fn each_body(c: &Bundle, at: usize, slots: &[u32], cx: &Context<'_>, f: impl Fn(&BodyState, &BodyMass)) {
    for (lane, (&a, &b)) in c.a.iter().zip(&c.b).enumerate() {
        let Ok(here) = u32::try_from(at * super::wide::LANES + lane) else { continue };
        for body in [a, b] {
            let Ok(i) = usize::try_from(body) else { continue };
            if body == super::STILL || slots.get(i) != Some(&here) {
                continue;
            }
            if let (Some(s), Some(m)) = (cx.state.get(i), cx.mass.get(i)) {
                f(s, m);
            }
        }
    }
}
