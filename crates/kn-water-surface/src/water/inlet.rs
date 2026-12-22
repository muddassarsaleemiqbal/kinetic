//! Tidal streams (`air-water-hydro.md` §1.2): the water a harbour's, an estuary's or a lagoon's mouth has to pass for the basin behind it to rise and fall with the
//! sea.
//!
//! The basin keeps level with the tide outside while its mouth is wide enough, so what goes through is its area times the tide's rate of rise, spread over the
//! mouth as deep as it stands then (M. P. O'Brien, "Equilibrium flow areas of inlets on sandy coasts", *J. Waterways Harbors Div.* ASCE 95, 1969; G. H.
//! Keulegan, *Tidal Flow in Entrances*, 1967, for a repletion coefficient past 2). It is strongest at half tide and slack at high and low water. The flood
//! runs in, the ebb out, fastest in midstream with a river's own spread across it, and past either end it spreads and dies within a mouth's width.
//!
//! A mouth too narrow to keep its basin level would run faster on a smaller share of the tide; that needs the basin's own level and is not here.

use kn_math::{DVec3, det};
use kn_units::{Meters, MetersPerSecond, SquareMeters};

use super::river::across;

/// A narrow mouth between the sea and a basin that fills through it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Inlet {
    /// Its middle, x and z.
    pub middle: [Meters; 2],
    /// The way in, x and z, of length one.
    pub inward: [f64; 2],
    /// How long and how wide it is, and how deep on the mean below the mean sea level.
    pub length: Meters,
    /// Its width.
    pub width: Meters,
    /// Its mean depth at mean sea level.
    pub depth: Meters,
    /// The basin's surface behind it.
    pub basin: SquareMeters,
}

impl Inlet {
    /// The mean stream through its mouth, inward, with the tide `level` over the mean sea level and rising at `rate`.
    #[must_use]
    pub fn mean(&self, level: Meters, rate: MetersPerSecond) -> MetersPerSecond {
        let section = self.width.value() * (self.depth.value() + level.value());
        MetersPerSecond::new(if section > 0.0 { self.basin.value() * rate.value() / section } else { 0.0 })
    }

    /// The stream at (`x`, `z`) with that tide: nothing away from it.
    #[must_use]
    pub fn stream(&self, (x, z): (f64, f64), level: Meters, rate: MetersPerSecond) -> DVec3 {
        let [mx, mz] = self.middle.map(Meters::value);
        let [ix, iz] = self.inward;
        let (dx, dz) = (x - mx, z - mz);
        let (along, aside) = (dx * ix + dz * iz, dz * ix - dx * iz);
        let past = (along.abs() - 0.5 * self.length.value()) / self.width.value().max(1e-9);
        let spreads = 1.0 - det::clamp(past, 0.0, 1.0);
        let speed = self.mean(level, rate).value() * spreads * across(aside, self.width.value());
        DVec3::new(ix, 0.0, iz) * speed
    }
}
