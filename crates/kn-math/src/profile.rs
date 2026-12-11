//! Where a step's time and work go, for finding what to make faster. Compiled in only with the `profile` feature
//! (`cargo run --release -p kn-stress --example probe --features profile -- a`); without it every function here is a
//! plain call or nothing, and [`ENABLED`] is `false`, so a caller's own bookkeeping folds away. Nothing here ever
//! feeds back into the simulation. Every core crate reports through this one module.
//!
//! - [`phase`]: wall time spent in a named phase, summed over its calls. Called inside parallel tasks, the sum over
//!   the tasks is the busy time of every thread that ran them, which, unlike the process's CPU time, leaves out the
//!   thread pool's spinning.
//! - [`count`]: a named count of work (iterations, element passes, substeps), summed.

#[cfg(feature = "profile")]
use std::sync::{Mutex, PoisonError};

/// Whether the `profile` feature is on.
pub const ENABLED: bool = cfg!(feature = "profile");

/// Each phase's name, total milliseconds and number of calls, in the order first seen.
#[cfg(feature = "profile")]
static PHASES: Mutex<Vec<(&'static str, f64, u32)>> = Mutex::new(Vec::new());

/// Each count's name, total and number of calls, in the order first seen.
#[cfg(feature = "profile")]
static COUNTS: Mutex<Vec<(String, u64, u64)>> = Mutex::new(Vec::new());

/// Runs `f`, adding its wall time to phase `name`.
#[cfg(feature = "profile")]
pub fn phase<T>(name: &'static str, f: impl FnOnce() -> T) -> T {
    let start = std::time::Instant::now();
    let out = f();
    let ms = start.elapsed().as_secs_f64() * 1e3;
    let mut phases = PHASES.lock().unwrap_or_else(PoisonError::into_inner);
    match phases.iter_mut().find(|p| p.0 == name) {
        Some(p) => {
            p.1 += ms;
            p.2 += 1;
        }
        None => phases.push((name, ms, 1)),
    }
    out
}

/// Runs `f` (the `profile` feature is off, so nothing is timed).
#[cfg(not(feature = "profile"))]
#[inline(always)]
pub fn phase<T>(_name: &'static str, f: impl FnOnce() -> T) -> T {
    f()
}

/// Adds `n` to count `name`. A name built with `format!` should be built only when [`ENABLED`].
#[cfg(feature = "profile")]
pub fn count(name: &str, n: u64) {
    let mut counts = COUNTS.lock().unwrap_or_else(PoisonError::into_inner);
    match counts.iter_mut().find(|c| c.0 == name) {
        Some(c) => {
            c.1 += n;
            c.2 += 1;
        }
        None => counts.push((name.to_owned(), n, 1)),
    }
}

/// Counts nothing (the `profile` feature is off).
#[cfg(not(feature = "profile"))]
#[inline(always)]
pub fn count(_name: &str, _n: u64) {}

/// Each phase's name, total milliseconds and number of calls since the last call, and starts again.
#[cfg(feature = "profile")]
#[must_use]
pub fn take() -> Vec<(&'static str, f64, u32)> {
    core::mem::take(&mut *PHASES.lock().unwrap_or_else(PoisonError::into_inner))
}

/// Each count's name, total and number of calls since the last call, sorted by name, and starts again.
#[cfg(feature = "profile")]
#[must_use]
pub fn take_counts() -> Vec<(String, u64, u64)> {
    let mut counts = core::mem::take(&mut *COUNTS.lock().unwrap_or_else(PoisonError::into_inner));
    counts.sort_by(|a, b| a.0.cmp(&b.0));
    counts
}
