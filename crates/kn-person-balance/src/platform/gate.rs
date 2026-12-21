//! The feed-forward's persistence gate and low-pass (§2.2, step 1).

use kn_math::{DVec3, det};
use kn_units::Seconds;

/// The persistence window, in 240 Hz steps: 40 ms.
pub const WINDOW: usize = 10;
/// The low-pass's corner, Hz.
const CORNER: f64 = 4.0;

/// Passes the part of the support's acceleration that has lasted [`WINDOW`] steps, low-passed at 4 Hz.
///
/// Each axis passes the smallest magnitude it has held over the window when it kept one sign throughout, and nothing
/// otherwise: what persisted. The ring buffer is indexed by the step number, so the same steps give the same bits.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Gate {
    ring: [DVec3; WINDOW],
    filled: usize,
    out: DVec3,
}

impl Default for Gate {
    fn default() -> Self {
        Self { ring: [DVec3::ZERO; WINDOW], filled: 0, out: DVec3::ZERO }
    }
}

impl Gate {
    /// Takes the support's solved acceleration at step `step`, `dt` long, and gives the feed-forward.
    pub fn push(&mut self, step: u64, accel: DVec3, dt: Seconds) -> DVec3 {
        let slot = usize::try_from(step % u64::try_from(WINDOW).unwrap_or(1)).unwrap_or(0);
        if let Some(s) = self.ring.get_mut(slot) {
            *s = accel;
        }
        self.filled = (self.filled + 1).min(WINDOW);
        let lasted = if self.filled < WINDOW { DVec3::ZERO } else { persisted(&self.ring) };
        let k = 1.0 - det::exp(-core::f64::consts::TAU * CORNER * dt.value());
        self.out += (lasted - self.out) * k;
        self.out
    }

    /// The feed-forward now.
    #[must_use]
    pub fn value(&self) -> DVec3 {
        self.out
    }

    /// Forgets everything (a teleport, `World::teleport`).
    pub fn reset(&mut self) {
        *self = Self::default();
    }
}

/// Each axis's smallest magnitude over `ring` when its sign held, else zero.
fn persisted(ring: &[DVec3; WINDOW]) -> DVec3 {
    let axis = |f: fn(&DVec3) -> f64| {
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for v in ring {
            lo = det::min(lo, f(v));
            hi = det::max(hi, f(v));
        }
        if lo > 0.0 {
            lo
        } else if hi < 0.0 {
            hi
        } else {
            0.0
        }
    };
    DVec3::new(axis(|v| v.x), axis(|v| v.y), axis(|v| v.z))
}
