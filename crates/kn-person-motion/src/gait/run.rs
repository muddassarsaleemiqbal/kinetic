//! A run's step from its speed (`person-body-balance.md` §2.1's running; `docs/decisions.md` §1265).
//!
//! Each foot stands alone for the contact time and the body flies for the aerial time after it.
//!
//! - **Contact:** `0.404 / √v` s, within 3 % of what Kong & de Heer measured of six distance runners from 3.5 to 5.4 m/s
//!   (216 ms down to 174 ms, both feet's mean: "Anthropometric, gait and strength characteristics of Kenyan distance
//!   runners", *J. Sports Sci. Med.* 7, 2008, table 4), carried on below. The ten men of Hamner & Delp stood longer, 343 ms
//!   at 2 m/s and 236 ms at 5.
//! - **Aerial:** Hamner & Delp's ("Muscle contributions to fore-aft and vertical body mass center accelerations over a range
//!   of running speeds", *J. Biomech.* 46, 2013, table 1), straight between their speeds and held past them.

use kn_math::det;
use kn_units::{Meters, MetersPerSecond, Seconds};

/// The contact time at 1 m/s, s.
const CONTACT: f64 = 0.404;
/// Speed, m/s, and aerial time, s.
const AERIAL: [[f64; 2]; 4] = [[2.0, 0.038], [3.0, 0.068], [4.0, 0.081], [5.0, 0.077]];
/// The slowest run its steps are for, m/s: under it people walk.
pub const SLOWEST: MetersPerSecond = MetersPerSecond::new(2.0);

/// A steady run's step.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Running {
    /// The time a foot stands.
    pub contact: Seconds,
    /// The time neither does, after it.
    pub aerial: Seconds,
}

/// The fastest the body of `kn-person-body`'s strength runs on level ground, m/s: what it came to when asked for more
/// (`docs/decisions.md` §1265).
const FASTEST: f64 = 4.5;
/// The energy a run costs for each metre and kilogram on a grade `i`, J, from the highest power of `i` down: Minetti et al.,
/// "Energy cost of walking and running at extreme uphill and downhill slopes", *J. Appl. Physiol.* 93, 2002.
const COST: [f64; 6] = [155.4, -30.4, -43.3, 46.3, 19.5, 3.6];
/// The steepest grade that polynomial was measured for.
const STEEPEST: f64 = 0.45;

impl Running {
    /// The fastest run on ground rising `grade` along the way: the same power as the fastest on the level.
    #[must_use]
    pub fn fastest(grade: f64) -> MetersPerSecond {
        let i = det::clamp(grade, 0.0, STEEPEST);
        let cost = COST.iter().fold(0.0, |sum, c| sum * i + c);
        MetersPerSecond::new(FASTEST * COST[5] / cost)
    }

    /// The step at `speed`, or at [`SLOWEST`] under it.
    #[must_use]
    pub fn at(speed: MetersPerSecond) -> Self {
        let v = det::max(speed.value(), SLOWEST.value());
        let mut aerial = AERIAL[0][1];
        for (a, b) in AERIAL.iter().zip(AERIAL.iter().skip(1)) {
            if v > a[0] {
                aerial = a[1] + (b[1] - a[1]) * det::min((v - a[0]) / (b[0] - a[0]), 1.0);
            }
        }
        let contact = CONTACT / det::sqrt(v);
        Self { contact: Seconds::new(contact), aerial: Seconds::new(aerial) }
    }

    /// Footfall to footfall.
    #[must_use]
    pub fn time(&self) -> Seconds {
        self.contact + self.aerial
    }

    /// The step's length at `speed`.
    #[must_use]
    pub fn length(&self, speed: MetersPerSecond) -> Meters {
        Meters::new(speed.value() * self.time().value())
    }

    /// The time a foot is off the ground: the other's stance and the flight on either side of it.
    #[must_use]
    pub fn swing(&self) -> Seconds {
        self.contact + self.aerial + self.aerial
    }
}
