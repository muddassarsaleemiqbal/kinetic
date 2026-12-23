//! What a load left standing on floating ice does to it over hours.
//!
//! - **It sags on.** Ice creeps under load, so a sheet goes on bending while the load stands. Its bending here is the sheet's own
//!   ([`crate::bearing`]) times `1 + a t^⅓`, `t` in hours: the empirical form that ice-cover work has used since Kobeko's, recorded by A. D. Kerr
//!   (*The Bearing Capacity of Floating Ice Plates*, CRREL and ARPA, 1975), who says its constants must come from experiment. The cube root
//!   is ice's own primary creep (J. W. Glen, *Proc. Royal Society* A228, 1955). `a` is fitted to Panfilov's field result, which Kerr gives: a load
//!   that must stand for six hours has to be under 0.4 of what the sheet bears at once. That fit takes a sheet's flooding and its breaking to
//!   grow alike with time, which is an estimate.
//! - **It floods.** Once the sheet has sagged by its freeboard, the water stands level with its top and comes up through its cracks and
//!   any hole. That is the published rule for taking a load off ice: drill a hole and go when the water reaches the top (R. Frederking and
//!   L. W. Gold, *Canadian Geotechnical Journal* 13, 1976, in the Canadian ice-road guides since). The pool then lies on the ice and weighs
//!   on it in its turn, which is why flooding runs away.
//! - **Driving on starts it again**, because the ice the load leaves springs most of the way back. Two hours in one place is the limit the
//!   guides give (L. W. Gold, *Canadian Geotechnical Journal* 8, 1971, p. 179; CSST 1996; IHSA 2014).

use kn_math::det;
use kn_units::{Meters, MetersPerSecond, Seconds};

/// Ice's density and fresh water's, kg/m³.
const ICE: f64 = 917.0;
const WATER: f64 = 1_000.0;
/// How slowly a load must go to count as standing still, m/s: slower than a crawl, since a load that goes on comes on to ice that has not
/// been bent.
const CRAWLS: f64 = 0.02;
/// Ice's primary creep against time, and the growth fitted to Panfilov's six hours at 0.4.
const PRIMARY: f64 = 1.0 / 3.0;
const GROWS: f64 = 1.5 / 1.817_120_592_832_139_7;
/// The two hours in one place that the ice-road guides allow.
pub const ALLOWED: Seconds = Seconds::new(7_200.0);

/// How far a sheet `thick` stands out of the water it floats on: how far it may sag before the water is level with its top.
#[must_use]
pub fn freeboard(thick: Meters) -> Meters {
    Meters::new(det::max(thick.value(), 0.0) * (1.0 - ICE / WATER))
}

/// How many times its own bending a sheet has bent after a load has stood on it for `hours`.
#[must_use]
pub fn grown(hours: f64) -> f64 {
    1.0 + GROWS * det::pow(det::max(hours, 0.0), PRIMARY)
}

/// The share of its short-term bending stiffness that leaves: a sheet's sag goes as `1 / √D`, so bending `grown` times over is a stiffness
/// of `1 / grown²`.
#[must_use]
pub fn softened(hours: f64) -> f64 {
    let grown = grown(hours);
    1.0 / (grown * grown)
}

/// How long a load has stood where it stands.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Standing {
    /// How long it has stood still.
    pub still: Seconds,
}

impl Standing {
    /// Nothing has stood yet.
    #[must_use]
    pub const fn new() -> Self {
        Self { still: Seconds::new(0.0) }
    }

    /// A step of `dt` with the load going at `going`: it goes on standing, or starts again where it has moved on.
    pub fn step(&mut self, going: MetersPerSecond, dt: Seconds) {
        let still = if going.value().abs() > CRAWLS { 0.0 } else { self.still.value() + dt.value() };
        self.still = Seconds::new(det::max(still, 0.0));
    }

    /// How long it has stood, in hours.
    #[must_use]
    pub fn hours(&self) -> f64 {
        self.still.value() / 3_600.0
    }

    /// The share of its stiffness the sheet under it has left.
    #[must_use]
    pub fn soft(&self) -> f64 {
        softened(self.hours())
    }

    /// How many times over the sheet under it has bent, which is also how much more of its strength a standing load asks of it: Panfilov's
    /// rule the other way about, a load that may stand six hours being 0.4 of what the sheet bears at once.
    #[must_use]
    pub fn grown(&self) -> f64 {
        grown(self.hours())
    }

    /// Whether it has stood longer than the guides allow in one place.
    #[must_use]
    pub fn overstayed(&self) -> bool {
        self.still.value() > ALLOWED.value()
    }
}

#[cfg(test)]
mod tests;
