//! Work that stays on the core that did it last.
//!
//! The thread pool hands a loop's pieces to whichever thread asks first, so a person's 90 kilobytes went from core to core with
//! each loop of a step, and four cores took a fifth longer over the same work than one (decisions §1378). Here the pieces fall in
//! as many runs as there are threads, and each thread takes its own run first, the same one in every loop whose pieces stand in
//! the same order; then what others have left. The order the pieces are done in changes nothing they give.

use core::ops::Range;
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

/// The pieces a thread's own run of a loop falls in, for the others to take some of if it is late.
const PIECES: usize = 4;

/// The runs that a loop over `n` things is done in by [`at_home`], none of fewer than `least` unless there is one alone: as many to a
/// thread as to any other, by the things that take the work, in `heavy` by their places in order, if there are enough of them (the
/// trees with joints among a yard's crates), else by all. So a tree falls to the same thread in every loop over the trees, whether it
/// goes over them all or over the heavy ones.
#[must_use]
pub fn runs(n: usize, least: usize, heavy: &[usize]) -> Vec<Range<usize>> {
    let pieces = (PIECES * rayon::current_num_threads()).min(n / least.max(1)).max(1);
    let cut = |k: usize| match heavy.get(k * heavy.len() / pieces) {
        _ if k == 0 => 0,
        _ if k == pieces => n,
        Some(&at) if heavy.len() >= pieces => at.min(n),
        _ => k * n / pieces,
    };
    (0..pieces).map(|k| cut(k)..cut(k + 1)).collect()
}

/// `items` in the `runs` of [`runs`].
pub fn split<'t, T>(mut items: &'t mut [T], runs: &[Range<usize>]) -> Vec<&'t mut [T]> {
    let mut out = Vec::with_capacity(runs.len());
    for run in runs {
        let (run, rest) = items.split_at_mut(run.len().min(items.len()));
        out.push(run);
        items = rest;
    }
    out
}

/// Does `work` on each of `items`, given its place too, in the runs of [`runs`], each thread its own first; what each gave, in order.
pub fn through<T: Send, R: Send>(
    items: &mut [T],
    (least, heavy): (usize, &[usize]),
    work: impl Fn(usize, &mut T) -> R + Sync + Send,
) -> Vec<R> {
    let runs = runs(items.len(), least, heavy);
    let each = |(run, items): (&Range<usize>, &mut [T])| -> Vec<R> {
        run.clone().zip(items).map(|(k, item)| work(k, item)).collect()
    };
    let mut done = at_home(runs.iter().zip(split(items, &runs)), each);
    if done.len() == 1 { done.pop().unwrap_or_default() } else { done.into_iter().flatten().collect() }
}

#[cfg(test)]
mod tests {
    use super::{at_home, runs, split, through};

    /// The runs cover everything once, in order, and share the heavy ones evenly, wherever those stand.
    #[test]
    fn runs_share_the_heavy_ones() {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(3).build().unwrap();
        let heavy: Vec<usize> = (0..60).map(|k| 500 + 3 * k).collect();
        for (n, least, heavy) in [(1_000, 1, &heavy[..]), (1_000, 300, &[]), (7, 1, &[2, 4]), (5, 64, &[]), (0, 1, &[])]
        {
            let runs = pool.install(|| runs(n, least, heavy));
            assert_eq!(runs.iter().cloned().flatten().collect::<Vec<_>>(), (0..n).collect::<Vec<_>>());
            if heavy.len() > 12 {
                let has: Vec<usize> = runs.iter().map(|r| heavy.iter().filter(|h| r.contains(h)).count()).collect();
                assert_eq!(has, [5; 12]);
            }
            let mut all: Vec<usize> = (0..n).collect();
            let sizes: Vec<usize> = split(&mut all, &runs).iter().map(|r| r.len()).collect();
            assert_eq!(sizes, runs.iter().map(ExactSizeIterator::len).collect::<Vec<_>>());
            let placed = pool.install(|| through(&mut all, (least, heavy), |k, x| k == core::mem::take(x)));
            assert_eq!(placed, vec![true; n]);
        }
    }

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
