//! Stages: a run of the packed solver's passes handed to the thread pool at once.
//!
//! A parallel loop costs about 30 µs to start and finish on the owner's Mac, and a substep has some twenty passes
//! (each colour of the warm start and of the two sweeps); a step of a 10,000-box pile spent about
//! 3 ms only starting and joining them. Here one broadcast runs a whole sequence of stages on every thread: each
//! stage's blocks are claimed one at a time from a shared counter by whichever thread is free, and no thread starts
//! a stage before every block of the one before is done (Box2D v3's solver stages; Catto, "Solver2D", 2024). A
//! block's constraints are locked by the thread that claimed it, so the claiming is safe, and the stages are the
//! barriers, so the result never depends on the number of threads or on which thread took which block.

use core::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Mutex, PoisonError};

use super::bundle::Bundle;
use super::state::{BodyMass, BodyState};

/// Bundles (of four constraints) per block.
pub(crate) const BLOCK: usize = 16;
/// Bodies per block.
pub(crate) const BODY_BLOCK: usize = 256;
/// Below this many bundles a run stays on the calling thread: the broadcast would cost more than it saves.
const PARALLEL: usize = 256;
/// Blocks of a run's largest stage for each thread taking part.
const BLOCKS_A_THREAD: usize = 2;
/// Spins before a waiting thread yields its core.
const SPINS: u32 = 128;

/// One stage of a run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Stage {
    /// A colour's rows for the step (when `true`, on its first substep) or anchors for the substep, from the
    /// substep's start poses, and its warm start: one pass, as they read nothing the warm start writes.
    Warm(usize, bool),
    /// A colour's soft Gauss-Seidel pass, biased or relaxing.
    Solve(usize, bool),
    /// Every body's position: its free motion plus what the contacts changed.
    Integrate,
    /// Every body's free motion over the substep, from where the last left it.
    Free,
}

impl Stage {
    /// The stage's kind, for the profile.
    fn name(self) -> &'static str {
        match self {
            Self::Warm(_, true) => "stage.prepare",
            Self::Warm(_, false) => "stage.refresh",
            Self::Solve(_, true) => "stage.bias",
            Self::Solve(_, false) => "stage.relax",
            Self::Integrate => "stage.integrate",
            Self::Free => "stage.free",
        }
    }
}

/// What a stage's work reads.
pub(crate) struct Context<'a> {
    pub(crate) state: &'a [BodyState],
    pub(crate) mass: &'a [BodyMass],
    pub(crate) lanes: &'a [super::bundle::Lanes],
    pub(crate) points: &'a [crate::world::ContactPoint],
    /// The substep, gravity, and the contacts' softness.
    pub(crate) h: f64,
    pub(crate) g: kn_math::DVec3,
    pub(crate) soft: crate::world::solve::Soft,
}

/// The bundles cut into blocks, each colour's blocks together. The overflow colour (one constraint a bundle, as
/// its constraints may share bodies) is one block, solved in order.
pub(crate) struct Blocks<'a> {
    blocks: Vec<Mutex<&'a mut [Bundle]>>,
    /// Each block's first bundle's index.
    starts: Vec<usize>,
    /// Each colour's range in `blocks`.
    colours: Vec<(usize, usize)>,
}

impl<'a> Blocks<'a> {
    /// `colours` are each colour's range of bundles, following one another from the start; the overflow colour,
    /// if any, is last.
    pub(crate) fn new(bundles: &'a mut [Bundle], colours: &[(usize, usize)], overflow: bool) -> Self {
        let mut blocks = Vec::new();
        let mut ranges = Vec::new();
        let mut starts = Vec::new();
        let mut at = 0;
        let mut rest = bundles;
        let last = colours.len().saturating_sub(1);
        for (k, &(s, e)) in colours.iter().enumerate() {
            let n = (e - s).min(rest.len());
            let (colour, tail) = core::mem::take(&mut rest).split_at_mut(n);
            rest = tail;
            let first = blocks.len();
            let size = if overflow && k == last { n.max(1) } else { BLOCK };
            for chunk in colour.chunks_mut(size) {
                starts.push(at);
                at += chunk.len();
                blocks.push(Mutex::new(chunk));
            }
            ranges.push((first, blocks.len()));
        }
        Self { blocks, starts, colours: ranges }
    }

    fn colour(&self, c: usize) -> (usize, usize) {
        self.colours.get(c).copied().unwrap_or((0, 0))
    }

    /// The number of blocks a stage has.
    fn count(&self, stage: Stage, bodies: usize) -> usize {
        match stage {
            Stage::Warm(c, _) | Stage::Solve(c, _) => {
                let (s, e) = self.colour(c);
                e - s
            }
            Stage::Integrate | Stage::Free => bodies.div_ceil(BODY_BLOCK),
        }
    }

    /// Runs a block of a stage.
    fn work(&self, stage: Stage, block: usize, cx: &Context<'_>) {
        if matches!(stage, Stage::Integrate | Stage::Free) {
            let start = block * BODY_BLOCK;
            let end = (start + BODY_BLOCK).min(cx.state.len());
            let (Some(state), Some(mass)) = (cx.state.get(start..end), cx.mass.get(start..end)) else { return };
            for (s, m) in state.iter().zip(mass) {
                if stage == Stage::Free {
                    m.integrate(s, cx.g, cx.h);
                } else {
                    let (dp, dth) = m.displacement(s.v.get(), s.w.get(), cx.h);
                    s.dp.set(dp);
                    s.dth.set(dth);
                }
            }
            return;
        }
        let index = match stage {
            Stage::Warm(c, _) | Stage::Solve(c, _) => self.colour(c).0 + block,
            Stage::Integrate | Stage::Free => block,
        };
        let Some(lock) = self.blocks.get(index) else { return };
        let start = self.starts.get(index).copied().unwrap_or(0);
        let mut guard = lock.lock().unwrap_or_else(PoisonError::into_inner);
        for (k, c) in guard.iter_mut().enumerate() {
            match stage {
                Stage::Warm(_, first) => {
                    let lanes = cx.lanes.get(start + k).copied().unwrap_or_default();
                    if first {
                        c.prepare(&lanes, cx.mass, cx.points, cx.h);
                    } else {
                        c.refresh(&lanes, cx.mass, cx.points, cx.h);
                    }
                    c.warm_start(cx.state);
                }
                Stage::Solve(_, bias) => c.solve(cx.state, cx.h, bias, cx.soft),
                Stage::Integrate | Stage::Free => {}
            }
        }
    }

    /// Runs the stages in order, each one's blocks shared among the pool's threads.
    pub(crate) fn run(&self, stages: &[Stage], cx: &Context<'_>) {
        let counts: Vec<usize> = stages.iter().map(|&s| self.count(s, cx.state.len())).collect();
        let bundles: usize = self.blocks.len() * BLOCK;
        if bundles < PARALLEL || rayon::current_num_threads() < 2 {
            for (&stage, &n) in stages.iter().zip(&counts) {
                for b in 0..n {
                    self.work(stage, b, cx);
                }
            }
            return;
        }
        let claimed: Vec<AtomicUsize> = stages.iter().map(|_| AtomicUsize::new(0)).collect();
        let done: Vec<AtomicUsize> = stages.iter().map(|_| AtomicUsize::new(0)).collect();
        // Threads that take part: enough for each to have a few blocks of the largest stage. The others leave at
        // once, as a thread with nothing to claim only adds to every barrier's wait (a 1,000-box pile's stages
        // took 0.68 ms a step on ten threads and 0.58 ms on four).
        let largest = counts.iter().copied().max().unwrap_or(0);
        let active = (largest / BLOCKS_A_THREAD).clamp(1, rayon::current_num_threads());
        rayon::broadcast(|ctx| {
            if ctx.index() >= active {
                return;
            }
            for (k, (&stage, &n)) in stages.iter().zip(&counts).enumerate() {
                let (Some(claim), Some(finished)) = (claimed.get(k), done.get(k)) else { return };
                let body = || {
                    loop {
                        let b = claim.fetch_add(1, Ordering::Relaxed);
                        if b >= n {
                            break;
                        }
                        self.work(stage, b, cx);
                        finished.fetch_add(1, Ordering::Release);
                    }
                    // The barrier: every block of this stage is done (and its writes seen) before the next starts.
                    let mut spins = 0;
                    while finished.load(Ordering::Acquire) < n {
                        if spins < SPINS {
                            core::hint::spin_loop();
                            spins += 1;
                        } else {
                            std::thread::yield_now();
                        }
                    }
                };
                // The first thread times each kind of stage, barrier to barrier (with the `profile` feature).
                if ctx.index() == 0 { crate::profile::phase(stage.name(), body) } else { body() }
            }
        });
    }
}
