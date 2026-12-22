//! G1 measured: each row's average and worst frame against its share, the whole's, and the hash on one thread and ten.

use super::{Rows, Shared};

/// One run of G1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Measured {
    /// Each row's average frame, ms.
    pub average: Rows,
    /// Each row's own worst frame, ms.
    pub worst: Rows,
    /// The whole frame's average and worst, ms.
    pub whole: (f64, f64),
    /// Whether every tick of soil was where it should be at the end.
    pub balanced: bool,
    /// The networks' failed and unconverged solves.
    pub faults: (u32, u32),
    /// The state's hash at the end.
    pub hash: u64,
}

/// Runs `warm` frames, then measures `frames`; and the site as it stands after them. `None` where it cannot be built.
#[must_use]
pub fn measure(warm: u32, frames: u32) -> Option<(Measured, Shared)> {
    let mut site = Shared::new()?;
    for _ in 0..warm {
        let _ = site.frame();
    }
    let mut out = Measured::default();
    for _ in 0..frames {
        let rows = site.frame();
        out.average.merge(&rows);
        out.worst.raise(&rows);
        out.whole.1 = out.whole.1.max(rows.total());
    }
    out.average = out.average.over(f64::from(frames.max(1)));
    out.whole.0 = out.average.total();
    out.balanced = site.works().balanced();
    out.faults = site.stage().solve_faults();
    out.hash = site.hash();
    Some((out, site))
}

/// The hash after `frames` frames on one thread and on ten.
#[must_use]
pub fn determinism(frames: u32) -> [Option<u64>; 2] {
    [1, 10].map(|threads| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().ok()?;
        pool.install(|| {
            let mut site = Shared::new()?;
            for _ in 0..frames {
                let _ = site.frame();
            }
            Some(site.hash())
        })
    })
}
