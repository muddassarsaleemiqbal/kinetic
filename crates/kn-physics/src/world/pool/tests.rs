//! Where a step's work runs: a pool the caller chose is kept, whatever its size, and the global pool's size is read
//! right wherever it is first read.

use super::{APART, Load, Place, fewer, global_threads, here, place, run, wide};

/// A pool of `threads` threads (made here, so a test that cannot make one fails plainly).
fn pool(threads: usize) -> rayon::ThreadPool {
    rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap()
}

/// The global pool's size read inside a one-thread pool is the global pool's, not that pool's: read there first, every
/// step after it, in every world, was sized as if the machine had one thread.
#[test]
fn the_global_size_is_read_outside_any_pool() {
    let outside = rayon::current_num_threads();
    assert_eq!(pool(1).install(global_threads), outside);
    assert_eq!(global_threads(), outside);
}

/// A thread outside every pool, the one thread of its own pool after a tiny world's step, and a thread of a pool
/// the caller chose are told apart; on a new thread, so the test's own thread is left as it was.
#[test]
fn the_three_places_are_told_apart() {
    std::thread::spawn(|| {
        assert_eq!(place(), Place::Outside);
        assert_eq!(pool(1).install(place), Place::Chosen(1));
        assert_eq!(pool(3).install(place), Place::Chosen(3));
        here(false, || ());
        assert_eq!(place(), Place::Own);
    })
    .join()
    .unwrap();
}

/// `wide` keeps a pool the caller chose (one thread asked for is one thread had), and takes work left on a thread's
/// own pool of one out to every thread.
#[test]
fn wide_keeps_a_chosen_pool_and_widens_its_own() {
    std::thread::spawn(|| {
        let threads = rayon::current_num_threads();
        assert_eq!(pool(1).install(|| wide(rayon::current_num_threads)), 1);
        here(false, || ());
        assert_eq!(wide(rayon::current_num_threads), threads);
    })
    .join()
    .unwrap();
}

/// A few links in a few trees step on the calling thread, and a few hundred links on half the threads or four, but the same
/// with people standing about, whose contact rows other threads can take, on all of them.
#[test]
fn people_standing_apart_step_on_every_thread() {
    std::thread::spawn(|| {
        let threads = rayon::current_num_threads();
        let on = |awake, trees, apart| run(Load { awake, trees, apart }, rayon::current_num_threads);
        assert_eq!(on(60, 4, 0), 1);
        assert_eq!(on(60, 4, APART), threads);
        assert_eq!(on(850, 300, APART - 1), threads.min(fewer(threads)));
        assert_eq!(on(850, 300, APART), threads);
        assert_eq!(pool(1).install(|| on(850, 300, APART)), 1);
    })
    .join()
    .unwrap();
}

/// Half the threads of a large machine, and four of a small one's.
#[test]
fn the_smaller_pool_has_four_threads_at_least() {
    assert_eq!([2, 4, 6, 8, 10, 16].map(fewer), [4, 4, 4, 4, 5, 8]);
}

/// A step whose pool is kept awake gives what it gives, inside another's loop and after a panic too, and never waits for a thread
/// that is not coming.
#[test]
fn a_kept_awake_pool_ends_with_its_step() {
    use rayon::prelude::*;
    let sum = || super::attend::attended(|| (0..1_000_u64).into_par_iter().sum::<u64>());
    for threads in [1, 2, 4] {
        let pool = pool(threads);
        assert_eq!(pool.install(sum), 499_500);
        let many: Vec<u64> = pool.install(|| (0..64).into_par_iter().map(|_| sum()).collect());
        assert!(many.iter().all(|&s| s == 499_500), "{threads} threads");
        let fell = std::panic::catch_unwind(core::panic::AssertUnwindSafe(|| {
            pool.install(|| super::attend::attended(|| assert_eq!(1, 2)));
        }));
        assert!(fell.is_err());
        assert_eq!(pool.install(sum), 499_500);
    }
}
