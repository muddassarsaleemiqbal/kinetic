//! The swing foot's path over the ground between two footfalls (`person-motion-interaction.md` §2.1, step 2).
//!
//! Along the ground the ankle follows a minimum-jerk path (Flash & Hogan, *J. Neurosci.* 5, 1985). Up and down it
//! follows two cubic Hermite halves with level ends, rising from the lift-off height to an apex and falling to the
//! footfall's. The apex is the lowest that keeps the sole a clearance over the ground at three probes along the
//! way, a quarter, half and three quarters through, each probe taking the highest ground the sole passes over
//! between its neighbours: so a stair's nose or a kerb under the swing is cleared, not only the two ends.

use kn_math::{DVec3, det};

use super::plan::{Ground, Sole};

/// How far the sole clears the highest ground under the swing, m (§2.1's `Δh_clear`).
pub const CLEARANCE: f64 = 0.06;
/// The probes along the swing.
const PROBES: [f64; 3] = [0.25, 0.5, 0.75];
/// The spacing of the ground's samples under a probe, m.
const SPACING: f64 = 0.01;

/// A swing from one ankle place to another.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SwingPath {
    /// The ankle at lift-off.
    pub from: DVec3,
    /// The ankle at the footfall.
    pub to: DVec3,
    /// The ankle's highest point.
    pub apex: f64,
}

/// The cubic Hermite rise with level ends, `3t² − 2t³`.
fn rise(t: f64) -> f64 {
    let t = det::clamp(t, 0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// The minimum-jerk share at `t`.
fn minimum_jerk(t: f64) -> f64 {
    let t = det::clamp(t, 0.0, 1.0);
    t * t * t * (10.0 - 15.0 * t + 6.0 * t * t)
}

impl SwingPath {
    /// The swing from ankle `from` to ankle `to` facing `heading` (a horizontal unit vector) over `ground`, the sole
    /// clearing it by [`CLEARANCE`] at each probe and the apex at least that over the higher end.
    #[must_use]
    pub fn over(from: DVec3, to: DVec3, heading: DVec3, sole: &Sole, ground: &impl Ground) -> Self {
        let ankle = sole.ankle.value();
        let mut apex = det::max(from.y, to.y) + CLEARANCE;
        let flat = |s: f64| {
            let p = from + (to - from) * minimum_jerk(s);
            DVec3::new(p.x, 0.0, p.z)
        };
        let edges = [0.0, 0.25, 0.5, 0.75, 1.0];
        for (i, s) in PROBES.iter().enumerate() {
            let (Some(&a), Some(&b)) = (edges.get(i), edges.get(i + 2)) else { continue };
            let lo = flat(a) - heading * sole.heel.value();
            let hi = flat(b) + heading * sole.toe.value();
            let n = (hi - lo).length() / SPACING;
            let mut top = f64::NEG_INFINITY;
            let mut k = 0.0;
            while k <= n + 1e-9 {
                let p = lo + (hi - lo) * (k / det::max(n, 1.0));
                top = det::max(top, ground.height(p.x, p.z));
                k += 1.0;
            }
            // The ankle at `s` is `end + (apex − end) w`; it must stand `ankle + CLEARANCE` over `top`.
            let (end, w) = if *s <= 0.5 { (from.y, rise(2.0 * s)) } else { (to.y, rise(2.0 * (1.0 - s))) };
            if w > 0.0 {
                apex = det::max(apex, end + (top + ankle + CLEARANCE - end) / w);
            }
        }
        Self { from, to, apex }
    }

    /// The ankle at `s` of the way through the swing (0 to 1).
    #[must_use]
    pub fn at(&self, s: f64) -> DVec3 {
        let s = det::clamp(s, 0.0, 1.0);
        let p = self.from + (self.to - self.from) * minimum_jerk(s);
        let y = if s <= 0.5 {
            self.from.y + (self.apex - self.from.y) * rise(2.0 * s)
        } else {
            self.to.y + (self.apex - self.to.y) * rise(2.0 * (1.0 - s))
        };
        DVec3::new(p.x, y, p.z)
    }
}
