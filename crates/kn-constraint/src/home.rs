//! Work that stays on the core that did it last.
//!
//! The thread pool hands a loop's pieces to whichever thread asks first, so a person's 90 kilobytes went from core to core with
//! each loop of a step, and four cores took a fifth longer over the same work than one (decisions §1378). Here the pieces fall in
//! as many runs as there are threads, and each thread takes its own run first, the same one in every loop whose pieces stand in
//! the same order; then what others have left. The order the pieces are done in changes nothing they give.

use core::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Mutex, PoisonError};

use rayon::prelude::*;

/// Rows that are worth handing to another thread, all told, in a loop that takes a glance at each.
const ROWS: usize = 1_000;

/// The islands a task of such a loop takes at least: one, or all where there are too few rows (one car's) to pay for the asking.
pub(crate) fn islands_a_task<T>(rows: &[Vec<T>]) -> usize {
    if rows.iter().map(Vec::len).sum::<usize>() > ROWS { 1 } else { rows.len().max(1) }
}

impl crate::Scene<'_> {
    /// The trees a loop over them all takes a task through, at least, for a task to go through some `links` links: a hundred people
    /// are a hundred trees of fifteen, each link a kilobyte apart from the next, and as many crates a hundred of one.
    pub(crate) fn trees_a_task(&self, links: usize) -> usize {
        (links / (self.joints.len() / self.trees.len().max(1) + 1)).max(1)
    }
}

/// A piece waiting for a thread, then what came of it.
enum Piece<T, R> {
    Waits(T),
    Taken,
    Done(R),
}

/// One thread's run of pieces: its first, one past its last, and the next to be taken.
struct Run {
    end: usize,
    next: AtomicUsize,
}

/// Does `work` on every one of `pieces`, each thread its own run first (module documentation), and returns what each gave, in
/// their order.
pub fn at_home<T: Send, R: Send>(pieces: impl IntoIterator<Item = T>, work: impl Fn(T) -> R + Sync + Send) -> Vec<R> {
    let threads = rayon::current_num_threads();
    let pieces: Vec<T> = pieces.into_iter().collect();
    let n = pieces.len();
    // With so few there is no telling whose is whose: the pool hands them out, and wakes no more threads than it must.
    if n < 2 * threads {
        return pieces.into_par_iter().map(work).collect();
    }
    let pieces: Vec<Mutex<Piece<T, R>>> = pieces.into_iter().map(|p| Mutex::new(Piece::Waits(p))).collect();
    let cut = |k: usize| k * n / threads;
    let runs: Vec<Run> = (0..threads).map(|k| Run { end: cut(k + 1), next: AtomicUsize::new(cut(k)) }).collect();
    let one = |k: usize| {
        let Some(piece) = pieces.get(k) else { return };
        let taken = core::mem::replace(&mut *piece.lock().unwrap_or_else(PoisonError::into_inner), Piece::Taken);
        if let Piece::Waits(p) = taken {
            let done = work(p);
            *piece.lock().unwrap_or_else(PoisonError::into_inner) = Piece::Done(done);
        }
    };
    let all = || {
        let own = rayon::current_thread_index().unwrap_or(0) % threads;
        for run in runs.iter().cycle().skip(own).take(threads) {
            while run.next.load(Ordering::Relaxed) < run.end {
                let k = run.next.fetch_add(1, Ordering::Relaxed);
                if k < run.end {
                    one(k);
                }
            }
        }
    };
    rayon::scope(|s| {
        for _ in 1..threads {
            s.spawn(|_| all());
        }
        all();
    });
    let done = |p: Mutex<Piece<T, R>>| match p.into_inner().unwrap_or_else(PoisonError::into_inner) {
        Piece::Done(r) => Some(r),
        _ => None,
    };
    pieces.into_iter().filter_map(done).collect()
}

#[cfg(test)]
mod tests {
    use super::at_home;

    /// Every piece is done once and its result stands in its place, however many threads and pieces there are, and whether the
    /// pieces are borrowed to be changed or not.
    #[test]
    fn every_piece_is_done_once_and_in_its_place() {
        for threads in [1, 3, 4] {
            let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap();
            for n in [0, 1, 2, 7, 1_000] {
                let mut all: Vec<u32> = (0..n).collect();
                let twice = pool.install(|| {
                    at_home(&mut all, |x| {
                        *x += 1;
                        2 * *x
                    })
                });
                assert_eq!(all, (1..=n).collect::<Vec<_>>());
                assert_eq!(twice, (1..=n).map(|x| 2 * x).collect::<Vec<_>>(), "{n} pieces on {threads} threads");
            }
        }
    }
}
