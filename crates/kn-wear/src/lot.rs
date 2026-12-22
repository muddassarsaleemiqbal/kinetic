//! What each part of a lot lasts: two bearings off one line, turning side by side under one load, do not seize in the same
//! minute (`damage-wear.md` §9.2, decision 6; `damage-wear-wear-faults.md` §2.4). A part's rated life is what a stated share
//! of them outlast; which one this is comes from the lot's seed and the part's own number and nothing else, so that a run
//! repeats exactly and a part keeps its fate wherever and whenever it is asked for. A lot with no seed has every part last
//! its rated life, for test benches and checks.
//!
//! - **Rolling bearings** spread by Weibull's law of slope 1.5, their rating the life 90 % outlast (the law behind ISO
//!   281:2007's life factor `a₁`): half last 3.5 times it.
//! - **Welds** spread by `log₁₀ N` with a standard deviation of 0.2, their design curve two of them under the mean
//!   (DNV-RP-C203's rule): the middle one lasts 2.5 times its curve.
//! - **Insulation, hoses and contacts** spread the same way by 0.15 about their rated lives, which are means already; the 0.15
//!   is this crate's estimate.

use core::f64::consts::TAU;

use kn_math::det;

use crate::{Bearing, Contact, Hose, Insulation};

/// Weibull's slope for rolling bearings, and the share of them that outlast their rating.
const SLOPE: f64 = 1.5;
const OUTLAST: f64 = 0.9;
/// A weld's spread in `log₁₀ N` and how many of it its design curve stands under the mean; the other parts' spread.
const WELD: [f64; 2] = [0.2, 2.0];
const OTHERS: f64 = 0.15;

/// A lot of parts.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Lot {
    /// Its seed; `None`, every part as rated.
    pub seed: Option<u64>,
}

impl Lot {
    /// A lot whose parts all last as rated.
    pub const RATED: Self = Self { seed: None };

    /// The lot of `seed`.
    #[must_use]
    pub const fn of(seed: u64) -> Self {
        Self { seed: Some(seed) }
    }

    /// Two numbers of its own for `part`, evenly spread inside 0 to 1.
    fn draw(self, part: u64) -> Option<[f64; 2]> {
        let first = mix(mix(self.seed?) ^ part);
        // The middles of 2³² even steps: never 0 nor 1.
        let even = |bits: u64| (f64::from(u32::try_from(bits >> 32).unwrap_or(0)) + 0.5) / 4_294_967_296.0;
        Some([even(first), even(mix(first))])
    }

    /// How many times its rated life the bearing `part` lasts.
    #[must_use]
    pub fn bearing_life(self, part: u64) -> f64 {
        self.draw(part).map_or(1.0, |[u, _]| det::pow(det::ln(u) / det::ln(OUTLAST), 1.0 / SLOPE))
    }

    /// How many times its design curve's life the weld `part` lasts (`kn_fatigue::Curve::lasting` takes it).
    #[must_use]
    pub fn weld_life(self, part: u64) -> f64 {
        let [spread, under] = WELD;
        self.draw(part).map_or(1.0, |u| det::pow(10.0, spread * (normal(u) + under)))
    }

    /// How many times its rated life any other `part` lasts.
    #[must_use]
    pub fn life(self, part: u64) -> f64 {
        self.draw(part).map_or(1.0, |u| det::pow(10.0, OTHERS * normal(u)))
    }

    /// `bearing` as the lot's `part`: its life goes with the cube of its rating.
    #[must_use]
    pub fn bearing(self, part: u64, mut bearing: Bearing) -> Bearing {
        bearing.dynamic *= det::pow(self.bearing_life(part), 1.0 / 3.0);
        bearing
    }

    /// `insulation` as the lot's `part`.
    #[must_use]
    pub fn insulation(self, part: u64, mut insulation: Insulation) -> Insulation {
        insulation.rated *= self.life(part);
        insulation
    }

    /// `hose` as the lot's `part`.
    #[must_use]
    pub fn hose(self, part: u64, mut hose: Hose) -> Hose {
        hose.impulses *= self.life(part);
        hose
    }

    /// `contact` as the lot's `part`.
    #[must_use]
    pub fn contact(self, part: u64, mut contact: Contact) -> Contact {
        contact.endurance *= self.life(part);
        contact
    }
}

/// `SplitMix64`'s step (Steele, Lea and Flood, *Fast splittable pseudorandom number generators*, OOPSLA 2014).
const fn mix(at: u64) -> u64 {
    let z = at.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    let z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// A normal deviate of two even ones (Box and Muller 1958).
fn normal([u, v]: [f64; 2]) -> f64 {
    det::sqrt(-2.0 * det::ln(u)) * det::cos(TAU * v)
}
