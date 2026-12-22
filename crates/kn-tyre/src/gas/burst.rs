//! When a tyre bursts (`tyres.md` §2.6, §3.2).
//!
//! Its cords hold about six times the pressure it is filled to: used 15-inch passenger tyres burst under water at 207 psi,
//! 1.43 MPa, on the mean (US DOT, *Pressure Effects on Worn Passenger Car Tire Carcasses*, rosap.ntl.bts.gov/view/dot/10191),
//! against a car tyre's 240 kPa. Heat takes that away: past 100 °C the bond between rubber and cord goes, and a carcass
//! at 145 °C comes apart by itself, its belts off its plies, whatever air is in it (`tyres.md` §2.6). **Estimates**: a
//! straight fall between the two, and other classes at a car tyre's six times.

use kn_units::{Kelvin, Pascals, SquareMeters};

/// The burst pressure over the placard's, cold.
const HELD: f64 = 6.0;
/// Where the carcass begins to lose its strength and where it has none left, K.
const SOFTENS: f64 = 373.15;
const GONE: f64 = 418.15;

/// The hole a burst leaves: a rent across the tread and down a sidewall, 200 mm by 50 mm.
pub const RENT: SquareMeters = SquareMeters::new(0.01);

/// The gauge pressure at which a tyre of placard pressure `placard` bursts, its carcass at `carcass`.
#[must_use]
pub fn burst_pressure(placard: Pascals, carcass: Kelvin) -> Pascals {
    let share = ((GONE - carcass.value()) / (GONE - SOFTENS)).clamp(0.0, 1.0);
    Pascals::new(HELD * placard.value().max(0.0) * share)
}
