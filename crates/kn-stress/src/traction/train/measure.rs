//! C3's budget (`tyres-tracks-rail.md` §6.2) and its measurement: frames timed after a warm-up, the process's peak
//! memory, and the state's hash on one thread and on the pool's.

use super::Train;
use crate::save::{RoundTrip, go_on};

/// C3's budget at 1×, ms a 60 fps frame of four steps: the traction's share and the whole, average and worst.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Budget {
    /// Traction, average and worst.
    pub traction: (f64, f64),
    /// The whole simulation, average and worst.
    pub total: (f64, f64),
}

/// §6.2's row for C3.
pub const BUDGET: Budget = Budget { traction: (0.5, 1.2), total: (4.0, 7.0) };

/// What a run measured, ms a frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Measured {
    /// Traction: average and worst.
    pub traction: (f64, f64),
    /// The whole: average and worst.
    pub total: (f64, f64),
    /// The process's peak resident memory after the run, MB, where the system reports it.
    pub peak_mb: Option<f64>,
}

/// A train of `wagons` wagons run `warm` frames, then `frames` timed. `None` if it cannot be built.
#[must_use]
pub fn measure(wagons: u32, warm: u32, frames: u32) -> Option<Measured> {
    let mut train = Train::new(wagons)?;
    for _ in 0..warm {
        train.frame();
    }
    let mut m = Measured::default();
    for _ in 0..frames {
        let s = train.frame();
        m.traction = (m.traction.0 + s.traction, m.traction.1.max(s.traction));
        m.total = (m.total.0 + s.total, m.total.1.max(s.total));
    }
    let n = f64::from(frames.max(1));
    (m.traction.0, m.total.0) = (m.traction.0 / n, m.total.0 / n);
    m.peak_mb = peak_mb();
    Some(m)
}

/// The hash of a train of `wagons` wagons after `frames` frames on the pool's threads, and on a pool of one thread.
#[must_use]
pub fn determinism(wagons: u32, frames: u32) -> (Option<u64>, Option<u64>) {
    let run = || {
        let mut train = Train::new(wagons)?;
        for _ in 0..frames {
            train.frame();
        }
        Some(train.hash())
    };
    let wide = run();
    let one = rayon::ThreadPoolBuilder::new().num_threads(1).build().ok().and_then(|pool| pool.install(run));
    (wide, one)
}

/// A train of `wagons` wagons saved after `before` frames and read back into a fresh one, then run `after` more
/// ([`crate::save::go_on`]). `None` if it cannot be built.
#[must_use]
pub fn round_trip(wagons: u32, before: u32, after: u32) -> Option<Result<RoundTrip, String>> {
    Some(go_on(Train::new(wagons)?, Train::new(wagons)?, before, after))
}

/// The process's peak resident set, MB, from `/proc/self/status` (Linux); `None` elsewhere.
fn peak_mb() -> Option<f64> {
    let status = std::fs::read_to_string("/proc/self/status").ok()?;
    let line = status.lines().find(|l| l.starts_with("VmHWM:"))?;
    let kb: f64 = line.split_whitespace().nth(1)?.parse().ok()?;
    Some(kb / 1024.0)
}
