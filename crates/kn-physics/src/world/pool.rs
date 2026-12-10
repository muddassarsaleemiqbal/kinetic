//! Which threads a step runs on. A step runs on one of a pool's threads, so each of its parallel loops is split
//! there and shared with the others: called from a thread outside the pool (the game's simulation thread, a test),
//! each of its some twenty loops was handed to the pool and waited on. A small world's step runs on a pool of half
//! the threads: its loops are too short to share among many, and each thread more only adds to their waits (a
//! 1,000-box pile, landed: 0.93 ms a step on the ten threads of the owner's Mac, 0.65-0.80 ms on four or five; at
//! 5,000 boxes the two are even). The results never depend on the pool (`tests::one_thread_and_many_give_the_same_bits`).

use std::sync::OnceLock;

/// Below this many awake trees a step runs on the smaller pool.
const SMALL: usize = 4_000;

/// The smaller pool, made when first wanted (`None` if it could not be).
static HALF: OnceLock<Option<rayon::ThreadPool>> = OnceLock::new();

/// Runs a step of a world with about `awake` awake trees on the pool that suits it.
pub(super) fn run(awake: usize, step: impl FnOnce() + Send) {
    if rayon::current_thread_index().is_some() {
        step();
        return;
    }
    let half = || {
        let threads = rayon::current_num_threads() / 2;
        (threads > 1).then(|| rayon::ThreadPoolBuilder::new().num_threads(threads).build().ok()).flatten()
    };
    match HALF.get_or_init(half) {
        Some(pool) if awake < SMALL => pool.install(step),
        _ => rayon::join(step, || ()).0,
    }
}
