//! Water on a fire (`damage-wear-impacts.md` §7.2; SFPE, *Handbook of Fire Protection Engineering*, 5th ed., ch. 42; Rasbash, *Fire Safety
//! Science* 1, 1986).
//!
//! Water puts a fire out by the heat it takes: 2.6 MJ for each kilogram that goes from a tap's temperature to steam. How much of it does so
//! depends on what it lands on and on how finely it is broken up.
//!
//! - **On a solid** it cools the face that gives off the vapour. Two grams a second on each square metre put wood, rubber and plastics out in
//!   tests ([`SOLID`]); a burning tyre that other flames play on takes more, by the heat they bring.
//! - **On a liquid that has to be warmed before it lights**, diesel or oil, a fog cools the surface back under its fire point, at some 9 litres
//!   a minute on a square metre ([`LIQUID`], the middle of NFPA 15's 6 to 20).
//! - **On petrol** it does not: that gives off its vapour however cold it is. A fog takes some of the flame's heat and no more.
//! - **A jet into a pool** goes under it, for fuel floats, and carries it off burning over a wider and thinner film ([`crate::Spill::floats`]).

use kn_units::{Kelvin, KilogramsPerSquareMeterSecond, Watts};

use crate::pool::Fuel;

/// What a kilogram takes from 15 °C to steam, J.
const TAKES: f64 = 2.61e6;
/// The least that puts out a burning solid that nothing else heats, kg/(m²·s).
pub const SOLID: f64 = 2.0e-3;
/// The least fog that puts out a pool of a liquid that does not light cold, kg/(m²·s).
pub const LIQUID: f64 = 0.15;
/// The most a fog takes off the burning of one that does (**estimate**).
const COLD: f64 = 0.4;
/// The share of a jet and of a fog that boils off on the face it hits (**estimates**; the rest runs off).
const BOILS: (f64, f64) = (0.1, 0.5);

/// Water as it lands.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Water {
    /// How much lands on a square metre each second.
    pub rate: KilogramsPerSquareMeterSecond,
    /// Whether it is a fog, of drops that ride down on the flame, or a jet.
    pub fog: bool,
}

impl Water {
    /// The heat it takes off a square metre of a hot face.
    #[must_use]
    pub fn takes(&self) -> f64 {
        TAKES * self.rate.value().max(0.0) * if self.fog { BOILS.1 } else { BOILS.0 }
    }

    /// The share of its free rate that a pool of `fuel` in air of `air` still burns at under it, and whether it goes out.
    #[must_use]
    pub fn leaves(&self, fuel: &Fuel, air: Kelvin) -> f64 {
        if !self.fog {
            return 1.0;
        }
        let share = (self.rate.value().max(0.0) / LIQUID).min(1.0);
        if fuel.flash_point > air { 1.0 - share } else { 1.0 - COLD * share }
    }

    /// Whether it puts out a solid that `flux` W/m² besides its own flame falls on.
    #[must_use]
    pub fn puts_out(&self, flux: f64) -> bool {
        // What two grams take, whole, answers for its own flame.
        self.rate.value() >= SOLID && self.takes() >= SOLID * TAKES * BOILS.0 + flux.max(0.0)
    }

    /// The heat that `area` square metres of it take, W.
    #[must_use]
    pub fn cools(&self, area: f64) -> Watts {
        Watts::new(self.takes() * area.max(0.0))
    }
}
