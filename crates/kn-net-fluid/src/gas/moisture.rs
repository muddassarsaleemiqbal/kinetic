//! The water compressed air carries (`validation.md` PNE-05). Air holds vapour up to its saturation pressure at its
//! temperature, whatever pressure the air itself is at, so squeezing it eight times over and cooling it back leaves
//! about seven eighths of its water as liquid: what fills a receiver's drain, and freezes in a truck's valves.
//!
//! The mixing ratio (kg of vapour a kg of dry air) is `r = ε e / (p − e)`, `ε` = 287.05/461.52 (ASHRAE *Handbook:
//! Fundamentals*, 2021, ch. 1), and the saturation pressure the Magnus form with Alduchov and Eskridge's coefficients
//! over water (*J. Appl. Meteor.* 35 (4), 1996), `kn-atmo`'s own (`moist.rs`), which this layer may not
//! depend on.
//!
//! The network carries no moisture: a [`Moisture`] is a volume's own books beside its receiver, moved each step by the
//! air that crossed in and out, as `kn-net-heat`'s `Transport` takes its flow from the fluid network.

use kn_units::{Kelvin, Kilograms, Pascals};

/// The ratio of dry air's gas constant to vapour's.
const EPSILON: f64 = 287.05 / 461.52;
/// Alduchov and Eskridge's coefficients over water: `e_s = A exp(B t / (t + C))`, `t` in °C.
const MAGNUS: (f64, f64, f64) = (610.94, 17.625, 243.04);

/// The vapour pressure that saturates at `temperature`.
#[must_use]
pub fn saturation(temperature: Kelvin) -> Pascals {
    let (a, b, c) = MAGNUS;
    let t = temperature.value() - 273.15;
    Pascals::new(a * libm::exp(b * t / (t + c)))
}

/// The temperature at which vapour at `partial` pressure saturates: compressed air's pressure dew point, given the
/// vapour's share of the pressure it is at.
#[must_use]
pub fn dew_point(partial: Pascals) -> Option<Kelvin> {
    let (a, b, c) = MAGNUS;
    let x = libm::log(partial.value() / a);
    Kelvin::new(c * x / (b - x) + 273.15)
}

/// The kilograms of vapour a kilogram of dry air holds with the vapour at `partial` of an absolute `pressure`.
#[must_use]
pub fn mixing_ratio(partial: Pascals, pressure: Pascals) -> f64 {
    let e = kn_math::det::clamp(partial.value(), 0.0, 0.99 * pressure.value());
    EPSILON * e / (pressure.value() - e)
}

/// The water in one volume of compressed air: its vapour, and the liquid lying in it.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Moisture {
    vapour: f64,
    liquid: f64,
}

impl Moisture {
    /// A volume holding `air` with `ratio` kg of vapour a kg, and no liquid.
    #[must_use]
    pub fn new(air: Kilograms, ratio: f64) -> Self {
        Self { vapour: air.value() * ratio, liquid: 0.0 }
    }

    /// Moves a step's air through it: `entered` came in carrying `ratio` kg of vapour a kg, and what leaves carries what
    /// the volume's air does, `left` of it going and `held` staying at an absolute `pressure` and `temperature`. What the
    /// air cannot hold there condenses first; where it could hold more, liquid lying in it evaporates.
    pub fn step(
        &mut self,
        (entered, ratio): (Kilograms, f64),
        (left, held): (Kilograms, Kilograms),
        pressure: Pascals,
        temperature: Kelvin,
    ) {
        self.vapour += entered.value() * ratio;
        let through = held.value() + left.value();
        if through <= 0.0 {
            return;
        }
        let most = through * mixing_ratio(saturation(temperature), pressure);
        let condensed = kn_math::det::max(self.vapour - most, -self.liquid);
        self.vapour = (self.vapour - condensed) * held.value() / through;
        self.liquid += condensed;
    }

    /// The liquid lying in it.
    #[must_use]
    pub fn liquid(&self) -> Kilograms {
        Kilograms::new(self.liquid)
    }

    /// The vapour its air carries.
    #[must_use]
    pub fn vapour(&self) -> Kilograms {
        Kilograms::new(self.vapour)
    }

    /// Lets what lies in it over `keeps` go: what stands above an outlet.
    pub fn pour(&mut self, keeps: f64) -> Kilograms {
        let over = kn_math::det::max(self.liquid - keeps, 0.0);
        self.liquid -= over;
        Kilograms::new(over)
    }

    /// Opens its drain: gives up its liquid.
    pub fn drain(&mut self) -> Kilograms {
        Kilograms::new(core::mem::take(&mut self.liquid))
    }
}
