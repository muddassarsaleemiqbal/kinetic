//! Stages: a run of the packed solver's passes handed to the thread pool at once.
//!
//! A parallel loop costs about 30 µs to start and finish on the owner's Mac, and a substep has some twenty passes
//! (each colour of the warm start, the two sweeps and three projections); a step of a 10,000-box pile spent about
//! 3 ms only starting and joining them. Here one broadcast runs a whole sequence of stages on every thread: each
//! stage's blocks are claimed one at a time from a shared counter by whichever thread is free, and no thread starts
//! a stage before every block of the one before is done (Box2D v3's solver stages; Catto, "Solver2D", 2024). A
//! block's constraints are locked by the thread that claimed it, so the claiming is safe, and the stages are the
//! barriers, so the result never depends on the number of threads or on which thread took which block.

use core::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Mutex, PoisonError};

use super::constraint::Constraint;
use super::state::{BodyMass, BodyState};

/// Constraints per block.
pub(crate) const BLOCK: usize = 64;
/// Bodies per block.
pub(crate) const BODY_BLOCK: usize = 256;
/// Below this many constraints a run stays on the calling thread: the broadcast would cost more than it saves.
const PARALLEL: usize = 1_024;
/// Spins before a waiting thread yields its core.
const SPINS: u32 = 128;

/// One stage of a run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Stage {
    /// Every constraint's anchors and masses, from the substep's start poses.
    Refresh,
    /// A colour's warm start.
    Warm(usize),
    /// A colour's soft Gauss-Seidel pass, biased or relaxing.
    Solve(usize, bool),
    /// Every body's position: its free motion plus what the contacts changed.
    Integrate,
    /// A colour's position pass (the first also sets the targets).
    Project(usize, usize),
}

/// What a stage's work reads.
pub(crate) struct Context<'a> {
    pub(crate) state: &'a [BodyState],
    pub(crate) mass: &'a [BodyMass],
    pub(crate) points: &'a [crate::world::ContactPoint],
    /// The substep, and the contacts' softness.
    pub(crate) h: f64,
    pub(crate) soft: crate::world::solve::Soft,
}

/// The constraints cut into blocks, each colour's blocks together; the overflow colour is one block, solved in
/// order.
pub(crate) struct Blocks<'a> {
    blocks: Vec<Mutex<&'a mut [Constraint]>>,
    /// Each colour's range in `blocks`.
    colours: Vec<(usize, usize)>,
}

impl<'a> Blocks<'a> {
    pub(crate) fn new(constraints: &'a mut [Constraint], colours: &[(usize, usize)], overflow: bool) -> Self {
        let mut blocks = Vec::new();
        let mut ranges = Vec::new();
        let mut rest = constraints;
        let last = colours.len().saturating_sub(1);
        // The colours' ranges follow one another from the start.
        for (k, &(s, e)) in colours.iter().enumerate() {
            let n = (e - s).min(rest.len());
            let (colour, tail) = core::mem::take(&mut rest).split_at_mut(n);
            rest = tail;
            let first = blocks.len();
            if overflow && k == last {
                blocks.push(Mutex::new(colour));
            } else {
                blocks.extend(colour.chunks_mut(BLOCK).map(Mutex::new));
            }
            ranges.push((first, blocks.len()));
        }
        Self { blocks, colours: ranges }
    }

    fn colour(&self, c: usize) -> (usize, usize) {
        self.colours.get(c).copied().unwrap_or((0, 0))
    }

    /// The number of blocks a stage has.
    fn count(&self, stage: Stage, bodies: usize) -> usize {
        match stage {
            Stage::Refresh => self.blocks.len(),
            Stage::Warm(c) | Stage::Solve(c, _) | Stage::Project(c, _) => {
                let (s, e) = self.colour(c);
                e - s
            }
            Stage::Integrate => bodies.div_ceil(BODY_BLOCK),
        }
    }

    /// Runs a block of a stage.
    fn work(&self, stage: Stage, block: usize, cx: &Context<'_>) {
        if stage == Stage::Integrate {
            let start = block * BODY_BLOCK;
            let end = (start + BODY_BLOCK).min(cx.state.len());
            let (Some(state), Some(mass)) = (cx.state.get(start..end), cx.mass.get(start..end)) else { return };
            for (s, m) in state.iter().zip(mass) {
                s.dp.set(m.dx + (s.v.get() - m.v_free) * cx.h);
                s.dth.set(m.dth + (s.w.get() - m.w_free) * cx.h);
            }
            return;
        }
        let index = match stage {
            Stage::Warm(c) | Stage::Solve(c, _) | Stage::Project(c, _) => self.colour(c).0 + block,
            _ => block,
        };
        let Some(lock) = self.blocks.get(index) else { return };
        let mut guard = lock.lock().unwrap_or_else(PoisonError::into_inner);
        for c in guard.iter_mut() {
            match stage {
                Stage::Refresh => c.refresh(cx.mass, cx.points),
                Stage::Warm(_) => c.warm_start(cx.state, cx.mass),
                Stage::Solve(_, bias) => c.solve(cx.state, cx.mass, cx.h, bias, cx.soft),
                Stage::Project(_, pass) => {
                    if pass == 0 {
                        c.set_targets(cx.state, cx.mass, cx.h);
                    }
                    c.project(cx.state, cx.mass);
                }
                Stage::Integrate => {}
            }
        }
    }

    /// Runs the stages in order, each one's blocks shared among the pool's threads.
    pub(crate) fn run(&self, stages: &[Stage], cx: &Context<'_>) {
        let counts: Vec<usize> = stages.iter().map(|&s| self.count(s, cx.state.len())).collect();
        let constraints: usize = self.blocks.len() * BLOCK;
        if constraints < PARALLEL || rayon::current_num_threads() < 2 {
            for (&stage, &n) in stages.iter().zip(&counts) {
                for b in 0..n {
                    self.work(stage, b, cx);
                }
            }
            return;
        }
        let claimed: Vec<AtomicUsize> = stages.iter().map(|_| AtomicUsize::new(0)).collect();
        let done: Vec<AtomicUsize> = stages.iter().map(|_| AtomicUsize::new(0)).collect();
        rayon::broadcast(|_| {
            for (k, (&stage, &n)) in stages.iter().zip(&counts).enumerate() {
                let (Some(claim), Some(finished)) = (claimed.get(k), done.get(k)) else { return };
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
            }
        });
    }
}
