//! Keeping a pool's threads awake through a step.
//!
//! A step is some dozen parallel loops with short stretches between them that one thread runs alone. A pool's thread with nothing
//! to do goes to sleep within microseconds, and waking it takes the system 50 to 100, one waking the next: each loop then began on
//! one thread, and a hundred people's step gave a third of its time to waking (decisions §1377). So the other threads are asked in
//! as a step begins and look for work without sleeping until it is over. What they run, and so the results, stay the same.

use core::hint::spin_loop;
use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

/// Looks a waiting thread takes, one after another, before it lets another program have its core between them.
const LOOKS: u32 = 64;
/// Turns the step waits for the others to come in, at most: some 100 µs. A pool busy with other work is not waited for.
const TURNS: u32 = 4_000;
/// Set in [`Hall::state`] once no more come in.
const SHUT: usize = !(usize::MAX >> 1);

/// Where the threads wait.
#[derive(Default)]
struct Hall {
    /// How many came in, and [`SHUT`].
    state: AtomicUsize,
    /// The step is over.
    over: AtomicBool,
}

/// Says the step is over when dropped, whether it ended or panicked.
struct Step<'h>(&'h Hall);

impl Drop for Step<'_> {
    fn drop(&mut self) {
        self.0.over.store(true, Ordering::Release);
    }
}

impl Hall {
    /// Comes in, unless it is shut, and takes work until the step is over. None may come in later than the step's start: a thread
    /// that waits inside a piece of the step's work takes whatever is queued, and would stay here with that piece unfinished.
    fn attend(&self) {
        let comes = |s: usize| (s & SHUT == 0).then_some(s + 1);
        if self.state.try_update(Ordering::AcqRel, Ordering::Acquire, comes).is_err() {
            return;
        }
        let mut idle = 0;
        while !self.over.load(Ordering::Acquire) {
            if rayon::yield_now() == Some(rayon::Yield::Executed) {
                idle = 0;
            } else if idle < LOOKS {
                idle += 1;
                spin_loop();
            } else {
                std::thread::yield_now();
            }
        }
    }

    /// Waits a little for `others` to come in, then shuts.
    fn gather(&self, others: usize) {
        for _ in 0..TURNS {
            if self.state.load(Ordering::Acquire) >= others {
                break;
            }
            spin_loop();
        }
        self.state.fetch_or(SHUT, Ordering::AcqRel);
    }
}

/// Runs `step` on this thread of a pool, the pool's others awake till its end (module documentation).
pub(super) fn attended<R: Send>(step: impl FnOnce() -> R + Send) -> R {
    let others = rayon::current_num_threads().saturating_sub(1);
    if others == 0 || rayon::current_thread_index().is_none() {
        return step();
    }
    let hall = Hall::default();
    rayon::scope(|s| {
        let over = Step(&hall);
        for _ in 0..others {
            s.spawn(|_| hall.attend());
        }
        hall.gather(others);
        let out = step();
        drop(over);
        out
    })
}
