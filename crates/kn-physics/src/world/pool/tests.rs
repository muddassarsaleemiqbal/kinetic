//! Where a step's work runs: a pool the caller chose is kept, whatever its size, and the global pool's size is read
//! right wherever it is first read.

use super::{Place, global_threads, here, place, wide};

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
