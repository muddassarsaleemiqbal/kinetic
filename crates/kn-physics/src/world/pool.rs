//! Which threads a step runs on. A step runs on one of a pool's threads, so each of its parallel loops is split
//! there and shared with the others: called from a thread outside the pool (the game's simulation thread, a test),
//! each of its some twenty loops was handed to the pool and waited on. A small world's step runs on a pool of half
//! the threads, and no fewer than four ([`FEWEST`]): its loops are too short to share among many, and each thread
//! more only adds to their waits (a 1,000-box pile, landed: 0.93 ms a step on the ten threads of the owner's Mac,
//! 0.65-0.80 ms on four or five; at 5,000 boxes the two are even). A tiny world's step runs on the calling thread itself, made the one thread of a
//! pool of its own, so nothing is handed to another thread: when other work holds the cores, a thread handed a
//! step can wait a whole time slice for one. A world of any size with many jointed bodies standing apart, people above
//! all, runs on all of them: its loops are few and long ([`Load::apart`]). A step called from inside a pool the caller chose (not that one-thread
//! pool of its own) runs there, whatever its size: a caller that asks for one thread gets one (decisions §487). The
//! results never depend on the pool (`tests::one_thread_and_many_give_the_same_bits`).

mod quicker;

pub use quicker::Quicker;

use std::cell::OnceCell;
use std::sync::OnceLock;

/// Below this many awake links a step runs on the smaller pool. Links, not trees: a fleet of twenty 532-link
/// machines, 10,640 links in a few hundred trees, ran its physics 8 % faster on all ten threads (12.98 → 11.95 ms a
/// step), while one machine (532) and the collapse (1,940) ran 14 % and 15 % faster on five.
const SMALL: usize = 4_000;

/// The fewest threads of the smaller pool. That half are enough was found on ten; half of four are two, which took half as long
/// again for the collapse as four did (decisions §1506).
const FEWEST: usize = 4;

/// Below this many trees in all a step runs on the calling thread.
const TINY: usize = 128;

/// From this many contact rows apart on, or joints' to match,, a step runs on all the threads, however few its links and trees
/// ([`Load::apart`]).
const APART: usize = 200;

/// What a world's step weighs, for the threads that suit it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Load {
    /// About its awake links.
    pub(super) awake: usize,
    /// Its trees in all.
    pub(super) trees: usize,
    /// The work its last step had on jointed bodies outside the island with the most of it, in contact rows, those of
    /// joints counted as what they cost: what other threads could take. A person standing brings some 50 to 120, and each costs tens of times a joint's row, as
    /// every sweep walks its body's joints: fifty of them, 850 links, kept a step of 45 ms to two threads of four
    /// (decisions §969).
    pub(super) apart: usize,
}

/// The global pool's threads, read once ([`global_threads`]).
static THREADS: OnceLock<usize> = OnceLock::new();

/// The pools a step is handed to: half the threads, and all of them (for a caller that is a pool of its own, which
/// cannot reach the global pool). `None` if one could not be made.
static HALF: OnceLock<Option<rayon::ThreadPool>> = OnceLock::new();
static FULL: OnceLock<Option<rayon::ThreadPool>> = OnceLock::new();

thread_local! {
    /// The calling thread as the one thread of its own pool, made when first wanted (`None` if it could not be).
    static OWN: OnceCell<Option<rayon::ThreadPool>> = const { OnceCell::new() };
}

/// What each thread of the step's own pools runs as it starts, given its index and its pool's size: the host's
/// thread plan (a thread's QoS class, `kn-loadbench`), set before the first step ([`set_thread_start`]).
static START: OnceLock<fn(usize, usize)> = OnceLock::new();

/// Sets what each thread of the pools a step may be handed to ([`run`]: half the threads, or all of them for a caller
/// in a pool of its own) runs as it starts, given its index and its pool's size, as the global pool's start handler
/// does for its threads. Returns `false`, and changes nothing, once a handler is set or a pool is made: the first
/// pool made sets the handler to none, so the two cannot race (the round 18 review, nit 4: a pool made on another
/// thread between the check and the set missed the handler).
pub fn set_thread_start(handler: fn(usize, usize)) -> bool {
    START.set(handler).is_ok()
}

/// A start handler that does nothing.
fn no_start(_: usize, _: usize) {}

/// A pool of `threads` threads, if that is more than one and it could be made.
fn pool(threads: usize) -> Option<rayon::ThreadPool> {
    let start = *START.get_or_init(|| no_start);
    (threads > 1)
        .then(|| {
            rayon::ThreadPoolBuilder::new().num_threads(threads).start_handler(move |i| start(i, threads)).build().ok()
        })
        .flatten()
}

/// Where the calling thread is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Place {
    /// In no pool.
    Outside,
    /// The one thread of its own pool ([`here`]), where an earlier tiny world's step left it.
    Own,
    /// In a pool the caller chose, of this many threads.
    Chosen(usize),
}

/// Where the calling thread is. A thread is its own pool's thread for good once it is made one (rayon keeps it
/// registered), and it can be no other pool's thread then, so its own pool is known by having been made.
fn place() -> Place {
    if rayon::current_thread_index().is_none() {
        return Place::Outside;
    }
    if OWN.with(|cell| cell.get().is_some_and(Option::is_some)) {
        return Place::Own;
    }
    Place::Chosen(rayon::current_num_threads())
}

/// The global pool's threads, read once. Read on a thread of a pool (a caller's, or its own of one thread) that
/// pool's size would be read instead, and every step after it, in every world, would be sized by it: the global
/// pool's size is read on a new thread outside every pool then (1 if it cannot be made).
fn global_threads() -> usize {
    *THREADS.get_or_init(|| {
        if rayon::current_thread_index().is_none() {
            return rayon::current_num_threads();
        }
        std::thread::spawn(rayon::current_num_threads).join().unwrap_or(1)
    })
}

/// The threads of the smaller pool on a machine of `threads`.
const fn fewer(threads: usize) -> usize {
    let half = threads / 2;
    if half < FEWEST { FEWEST } else { half }
}

/// Runs a step that weighs `load` on the threads that suit it, and returns what it returns.
pub(super) fn run<R: Send>(load: Load, step: impl FnOnce() -> R + Send) -> R {
    let on_pool = match place() {
        Place::Chosen(_) => return step(),
        Place::Own => true,
        Place::Outside => false,
    };
    let threads = global_threads();
    let light = load.apart < APART;
    if (light && load.trees < TINY) || threads < 2 {
        return here(on_pool, step);
    }
    let fewer = fewer(threads);
    if light
        && load.awake < SMALL
        && fewer < threads
        && let Some(half) = HALF.get_or_init(|| pool(fewer))
    {
        return half.install(|| attend::attended(step));
    }
    if !on_pool {
        return rayon::join(|| attend::attended(step), || ()).0;
    }
    match FULL.get_or_init(|| pool(threads)) {
        Some(full) => full.install(|| attend::attended(step)),
        None => step(),
    }
}

/// Runs `work` on all the global pool's threads, unless the caller chose a pool for it, and returns its result. A
/// tiny world's step makes the calling thread the one thread of a pool of its own and leaves it there (see [`run`]),
/// so later parallel work on that thread (the networks coupled to the world) ran alone: scene C's 44 harnesses were
/// solved one after another, 4.2 ms a step instead of the pool's share of it. In a pool the caller chose, of any
/// size, `work` runs there, as a step does.
pub fn wide<R: Send>(work: impl FnOnce() -> R + Send) -> R {
    match place() {
        // Handed to the global pool whole, so its loops are split there rather than each handed over and waited on.
        Place::Outside => return rayon::join(work, || ()).0,
        Place::Chosen(_) => return work(),
        Place::Own => {}
    }
    let threads = global_threads();
    match FULL.get_or_init(|| pool(threads)) {
        Some(full) => full.install(work),
        None => work(),
    }
}

/// Runs a step on the calling thread: as the one thread of its own pool, so its parallel loops stay here too.
fn here<R: Send>(on_pool: bool, step: impl FnOnce() -> R + Send) -> R {
    if on_pool {
        return step();
    }
    let own = || rayon::ThreadPoolBuilder::new().num_threads(1).use_current_thread().build().ok();
    OWN.with(move |cell| match cell.get_or_init(own) {
        Some(pool) => pool.install(step),
        None => step(),
    })
}

mod attend;
#[cfg(test)]
mod tests;
