//! A run of the packed solver's stages as a graph of blocks: each block waits only for the earlier blocks that touch
//! something it touches (a body, its own bundles, the ropes), not for every block of the stage before it.
//!
//! The colours are there so that one stage's blocks share no body and can run at once. Between stages, each waited for
//! every block of the one before, a barrier. In scene G's settled pile a colour has some twenty bundles, and nearly
//! every one holds a sliding patch that takes 9 to 32 of the relaxing pass's sweeps while the rest take about four, so
//! at each of the step's 128 barriers nine threads waited on one (the slowest blocks were 0.93 ms of the relaxing
//! pass's 1.47 ms a step; `docs/decisions.md` §49).
//!
//! Here each thing a block touches is handed on from block to block in the stages' order, as the barriers did, so
//! every body, bundle and rope sees the same updates in the same order and the result is the same bit for bit, on any
//! number of threads; but a block waits only for those it shares something with, and the other threads run on through
//! the rest of the pile. This is a loop with point-to-point waits between its dependent iterations in place of a
//! barrier between levels (Cytron, "Doacross: beyond vectorization for multiprocessors", ICPP 1986; Anderson and Saad,
//! "Solving sparse triangular linear systems on parallel computers", *Int. J. High Speed Computing* 1(1), 1989, on
//! self-scheduling against level scheduling).
//!
//! Blocks are claimed in the stages' order from a shared counter. A thread whose claimed block is not ready keeps it
//! aside and claims the next, up to [`STASH`] of them, running whichever of them is ready first, oldest first. It never
//! deadlocks: the earliest unfinished block has every block it waits for finished, and it is the oldest kept aside by
//! the thread that claimed it, or not yet claimed.

use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

/// Blocks a thread keeps aside while what they wait for runs.
const STASH: usize = 4;
/// Spins before a waiting thread yields its core.
const SPINS: u32 = 128;
/// No block yet.
const NONE: usize = usize::MAX;

/// Each block's earlier blocks to wait for.
pub(crate) struct Order {
    /// Block `i` waits for `waits[starts[i]..starts[i + 1]]`.
    waits: Vec<usize>,
    starts: Vec<usize>,
}

impl Order {
    /// The order of `blocks` blocks over `things` things: `touches(i, touch)` calls `touch` with each thing block `i`
    /// reads or changes (each thing below `things`; one named twice is waited for once).
    pub(crate) fn new(blocks: usize, things: usize, mut touches: impl FnMut(usize, &mut dyn FnMut(usize))) -> Self {
        let mut last = vec![NONE; things];
        // The block that last added each block as one to wait for, so that none is added twice.
        let mut added = vec![NONE; blocks];
        let mut waits = Vec::new();
        let mut starts = Vec::with_capacity(blocks + 1);
        starts.push(0);
        for i in 0..blocks {
            touches(i, &mut |thing| {
                let Some(l) = last.get_mut(thing) else { return };
                let before = *l;
                if before != NONE
                    && before != i
                    && let Some(a) = added.get_mut(before)
                    && *a != i
                {
                    *a = i;
                    waits.push(before);
                }
                *l = i;
            });
            starts.push(waits.len());
        }
        Self { waits, starts }
    }

    /// The blocks block `i` waits for.
    fn waits(&self, i: usize) -> &[usize] {
        match (self.starts.get(i), self.starts.get(i + 1)) {
            (Some(&s), Some(&e)) => self.waits.get(s..e).unwrap_or(&[]),
            _ => &[],
        }
    }

    /// Runs every block with `work`, on `threads` of the pool's threads.
    pub(crate) fn run(&self, threads: usize, work: impl Fn(usize) + Sync) {
        let n = self.starts.len().saturating_sub(1);
        let done: Vec<AtomicBool> = (0..n).map(|_| AtomicBool::new(false)).collect();
        let next = AtomicUsize::new(0);
        // Acquire here and Release at a block's end: what a block wrote is seen by every block that waits for it.
        let ready = |i: usize| self.waits(i).iter().all(|&w| done.get(w).is_none_or(|d| d.load(Ordering::Acquire)));
        let finish = |i: usize| {
            work(i);
            if let Some(d) = done.get(i) {
                d.store(true, Ordering::Release);
            }
        };
        rayon::broadcast(|ctx| {
            if ctx.index() >= threads {
                return;
            }
            let mut stash = [NONE; STASH];
            let mut kept = 0;
            let mut spins = 0;
            loop {
                let held = stash.get(..kept).unwrap_or(&[]);
                if let Some(at) = held.iter().position(|&i| ready(i)) {
                    let i = held.get(at).copied().unwrap_or(NONE);
                    stash.copy_within(at + 1..kept, at);
                    kept -= 1;
                    finish(i);
                    spins = 0;
                    continue;
                }
                if kept < STASH {
                    let i = next.fetch_add(1, Ordering::Relaxed);
                    if i < n {
                        if ready(i) {
                            finish(i);
                        } else if let Some(s) = stash.get_mut(kept) {
                            *s = i;
                            kept += 1;
                        }
                        spins = 0;
                        continue;
                    }
                    if kept == 0 {
                        return;
                    }
                }
                if spins < SPINS {
                    core::hint::spin_loop();
                    spins += 1;
                } else {
                    std::thread::yield_now();
                }
            }
        });
    }
}

#[cfg(test)]
mod tests;
