//! C2 whole (`tyres-tracks-rail.md` §6.1–6.2): its dozer and its excavator, each at work on its own source scene's
//! ground (T3's rolling heap and T1's trench, `terrain.md` §7.1), timed together frame by frame against C2's budget.
//! The two sites share no ground and no bodies, so a frame of C2 is a frame of each, and its time their sum.

use crate::Hasher;
use crate::save::{RoundTrip, go_on};
use crate::terrain::Site;
use crate::traction::{dozer, excavator};

/// C2's budget at 1× (one dozer and one excavator), ms a 60 fps frame of four steps: the traction's share (the
/// tracks' rows and ruts) and the whole, average and worst (`tyres-tracks-rail.md` §6.2).
pub const BUDGET: Budget = Budget { traction: (0.3, 0.8), total: (3.5, 6.5) };

/// A scene's budget, ms a frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Budget {
    /// Traction, average and worst.
    pub traction: (f64, f64),
    /// The whole simulation, average and worst.
    pub total: (f64, f64),
}

/// What a run measured, ms a frame: average and worst.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Measured {
    /// Traction: average and worst.
    pub traction: (f64, f64),
    /// The whole: average and worst.
    pub total: (f64, f64),
}

/// `k` dozers and `k` excavators run `warm` frames, then `frames` timed, each frame's times summed over the two sites.
/// `None` if a scene cannot be built.
#[must_use]
pub fn measure(k: u32, warm: u32, frames: u32) -> Option<Measured> {
    let mut dozers = dozer::Scene::new(k)?;
    let mut diggers = excavator::Scene::new(k)?;
    for _ in 0..warm {
        let _ = (dozers.frame(), diggers.frame());
    }
    let mut m = Measured::default();
    for _ in 0..frames {
        let ((t0, r0), (t1, r1)) = (dozers.frame(), diggers.frame());
        let (total, traction) = (t0 + t1, r0 + r1);
        m.traction = (m.traction.0 + traction, m.traction.1.max(traction));
        m.total = (m.total.0 + total, m.total.1.max(total));
    }
    let n = f64::from(frames.max(1));
    (m.traction.0, m.total.0) = (m.traction.0 / n, m.total.0 / n);
    Some(m)
}

/// Each site's hash after `frames` frames of `k` machines, on the pool's threads and on a pool of one thread: the
/// dozers', then the excavators'.
#[must_use]
pub fn determinism(k: u32, frames: u32) -> [(Option<u64>, Option<u64>); 2] {
    [dozer::measure::determinism(k, frames), excavator::machine::determinism(k, frames)]
}

/// C2 saved after `before` frames and read back into fresh scenes, then run `after` more ([`crate::save::go_on`]): the
/// dozers' site and the excavators', their figures taken together. `None` if a scene cannot be built.
#[must_use]
pub fn round_trip(k: u32, before: u32, after: u32) -> Option<Result<RoundTrip, String>> {
    let dozers = [dozer::Scene::new(k)?.site, dozer::Scene::new(k)?.site];
    let diggers = [excavator::Scene::new(k)?.site, excavator::Scene::new(k)?.site];
    let trip = |[a, b]: [Site; 2], what: &str| go_on(a, b, before, after).map_err(|e| format!("{what}: {e}"));
    let both = trip(dozers, "the dozers").and_then(|d| Ok((d, trip(diggers, "the excavators")?)));
    Some(both.map(|(d, e)| {
        let mix = |a: u64, b: u64| {
            let mut h = Hasher::default();
            h.u64(a);
            h.u64(b);
            h.finish()
        };
        let [[d0, d1], [e0, e1]] = [d.after, e.after];
        RoundTrip { bytes: d.bytes + e.bytes, saved: mix(d.saved, e.saved), after: [mix(d0, e0), mix(d1, e1)] }
    }))
}
