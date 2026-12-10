//! Wall time spent in each phase of a step, for finding where a step's time goes. Compiled in only with the
//! `profile` feature (`cargo run --release -p kn-physics --example bench --features profile -- settle` turns it on
//! here); without it [`phase`] is a plain call and nothing is timed. The timings never feed back into the
//! simulation. Every physics crate times its phases through this one timer.

#[cfg(feature = "profile")]
use std::sync::{Mutex, PoisonError};

/// Each phase's name, total milliseconds and number of calls, in the order first seen.
#[cfg(feature = "profile")]
static PHASES: Mutex<Vec<(&'static str, f64, u32)>> = Mutex::new(Vec::new());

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

/// Each phase's name, total milliseconds and number of calls since the last call, and starts again.
#[cfg(feature = "profile")]
#[must_use]
pub fn take() -> Vec<(&'static str, f64, u32)> {
    core::mem::take(&mut *PHASES.lock().unwrap_or_else(PoisonError::into_inner))
}
