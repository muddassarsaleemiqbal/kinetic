//! Stages: a run of the packed solver's passes handed to the thread pool at once.
//!
//! A parallel loop costs about 30 µs to start and finish on the owner's Mac, and a substep has some twenty passes
//! (each colour of the warm start and of the two sweeps); a step of a 10,000-box pile spent about
//! 3 ms only starting and joining them. Here one broadcast runs a whole sequence of stages on every thread: each
//! stage's blocks are claimed one at a time from a shared counter by whichever thread is free, and no thread starts
//! a stage before every block of the one before is done (Box2D v3's solver stages; Catto, "Solver2D", 2024). A
//! block's constraints are locked by the thread that claimed it, so the claiming is safe, and the stages are the
//! barriers, so the result never depends on the number of threads or on which thread took which block.

use core::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::{Mutex, PoisonError};

use super::bundle::Bundle;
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
/// Spins before a waiting thread yields its core.
const SPINS: u32 = 128;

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
    /// The substep, gravity, and the contacts' softness.
    pub(crate) h: f64,
    pub(crate) g: kn_math::DVec3,
    pub(crate) soft: crate::solve::Soft,
    /// The most sweeps the relaxing pass gives a constraint (`Settings::contact_sweeps`).
    pub(crate) sweeps: usize,
    /// Constraints left unsettled at their last sweep, counted (a sum, the same in any order).
    pub(crate) unsettled: &'a AtomicU64,
}

/// The bundles cut into blocks, each colour's blocks together. The overflow colour (one constraint a bundle, as
/// its constraints may share bodies) is one block, solved in order.
pub(crate) struct Blocks<'a> {
    blocks: Vec<Mutex<&'a mut [Bundle]>>,
    /// Each block's first bundle's index.
    starts: Vec<usize>,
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
                blocks.push(Mutex::new(chunk));
            }
            ranges.push((first, blocks.len()));
        }
        Self { blocks, starts, colours: ranges, total_bundles, lone_ropes: Mutex::new(lone_ropes) }
    }

    fn colour(&self, c: usize) -> (usize, usize) {
        self.colours.get(c).copied().unwrap_or((0, 0))
    }

    /// Number of bundles in colour `c`.
    fn colour_bundles(&self, c: usize) -> usize {
        let (s, e) = self.colour(c);
        if s >= e {
            return 0;
        }
        let first = self.starts.get(s).copied().unwrap_or(0);
        let end = self.starts.get(e).copied().unwrap_or(self.total_bundles);
        end.saturating_sub(first)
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
                    r.solve(cx.state, cx.h);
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
                        each_body(c, at, cx.first, cx, |s, m| m.integrate(s, cx.g, cx.h));
                    }
                    let lanes = cx.lanes.get(at).copied().unwrap_or_default();
                    if first {
                        c.prepare(&lanes, (cx.mass, cx.bodies), cx.points, cx.h);
                    } else {
                        c.refresh(&lanes, (cx.mass, cx.bodies), cx.points, cx.h);
                    }
                    c.warm_start(cx.state);
                }
                Stage::Solve { bias, place, .. } => {
                    cx.unsettled.fetch_add(c.solve(cx.state, (cx.h, cx.sweeps), bias, cx.soft), Ordering::Relaxed);
                    if place {
                        each_body(c, at, cx.last, cx, |s, m| place_body(s, m, cx.h));
                    }
                }
                Stage::Integrate | Stage::Free | Stage::Loose | Stage::RopeWarm { .. } | Stage::RopeSolve => {}
            }
        }
    }

    /// Runs the stages in order, each one's blocks shared among the pool's threads.
    /// Coalesces consecutive tiny stages (`<= 2` blocks, or `<= 16` bundles for `Warm` / `Solve { bias: true }`) onto
    /// thread 0 with a single barrier at the end of the run.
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
        let tiny: Vec<bool> = stages
            .iter()
            .zip(&counts)
            .map(|(&s, &n)| match s {
                Stage::Warm { colour, .. } | Stage::Solve { colour, bias: true, .. } => {
                    n <= 2 || self.colour_bundles(colour) <= BLOCK
                }
                _ => n <= 2,
            })
            .collect();
        let claimed: Vec<AtomicUsize> = stages.iter().map(|_| AtomicUsize::new(0)).collect();
        let done: Vec<AtomicUsize> = stages.iter().map(|_| AtomicUsize::new(0)).collect();
        let largest = counts.iter().copied().max().unwrap_or(0);
        let active = (largest / BLOCKS_A_THREAD).clamp(1, rayon::current_num_threads());
        rayon::broadcast(|ctx| {
            let tid = ctx.index();
            if tid >= active {
                return;
            }
            let mut k = 0;
            while k < stages.len() {
                let n = counts.get(k).copied().unwrap_or(0);
                if tiny.get(k).copied().unwrap_or(false) {
                    let mut end = k + 1;
                    while end < stages.len() && tiny.get(end).copied().unwrap_or(false) {
                        end += 1;
                    }
                    let gate = end - 1;
                    if tid == 0 {
                        for j in k..end {
                            let (Some(&stage), Some(&cnt)) = (stages.get(j), counts.get(j)) else { continue };
                            if cnt > 0 {
                                kn_body::profile::phase(stage.name(), || {
                                    for b in 0..cnt {
                                        self.work(stage, b, cx);
                                    }
                                });
                            }
                        }
                        if end < stages.len()
                            && let Some(finished) = done.get(gate)
                        {
                            finished.store(1, Ordering::Release);
                        }
                    } else if end < stages.len()
                        && let Some(finished) = done.get(gate)
                    {
                        wait_for(finished, 1);
                    }
                    k = end;
                    continue;
                }
                let (Some(&stage), Some(claim), Some(finished)) = (stages.get(k), claimed.get(k), done.get(k)) else {
                    return;
                };
                let body = || {
                    loop {
                        let b = claim.fetch_add(1, Ordering::Relaxed);
                        if b >= n {
                            break;
                        }
                        self.work(stage, b, cx);
                        finished.fetch_add(1, Ordering::Release);
                    }
                    wait_for(finished, n);
                };
                if tid == 0 {
                    kn_body::profile::phase(stage.name(), body)
                } else {
                    body()
                }
                k += 1;
            }
        });
    }
}

#[inline(always)]
fn wait_for(done: &AtomicUsize, target: usize) {
    let mut spins = 0;
    while done.load(Ordering::Acquire) < target {
        if spins < SPINS {
            core::hint::spin_loop();
            spins += 1;
        } else {
            std::thread::yield_now();
        }
    }
}

/// A block of every body's free motion ([`Stage::Free`]) or position ([`Stage::Integrate`]).
fn bodies(stage: Stage, block: usize, cx: &Context<'_>) {
    let start = block * BODY_BLOCK;
    let end = (start + BODY_BLOCK).min(cx.state.len());
    let (Some(state), Some(mass)) = (cx.state.get(start..end), cx.mass.get(start..end)) else { return };
    for (s, m) in state.iter().zip(mass) {
        if stage == Stage::Free {
            m.integrate(s, cx.g, cx.h);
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
            m.integrate(s, cx.g, cx.h);
            place_body(s, m, cx.h);
        }
    }
}

/// A body's displacement and turn over the substep, from its velocities at the substep's end.
fn place_body(s: &BodyState, m: &BodyMass, h: f64) {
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
