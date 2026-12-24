//! What wets a body and its clothes, and how they dry (`person-physiology-camera.md` §1.2).
//!
//! - **Rain** falls on a standing person from above, and in the wind on their front: Fanger's projected areas (*Thermal
//!   Comfort*, 1970: 0.08 of the radiating skin from above and 0.3 from the side), and drops of 2 mm, which fall at
//!   6.5 m/s (Gunn and Kinzer, *J. Meteorology* 6, 1949). The clothes take it up until they are full.
//! - **Water** they stand or swim in soaks what is under it at once, and cools the skin there as water does.
//! - **Drying** takes its heat from the clothes: they stand at the temperature at which what the skin gives them is what the
//!   air takes, dry and by the water that leaves them, so wet clothes in a wind are far colder than their lost insulation
//!   alone would have them.

use kn_units::{Kelvin, Kilograms, MetersPerSecond, SquareMeters};

use super::environment::Clothing;

/// What wets the body now.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wet {
    /// How fast rain falls, as a depth of water (10 mm/h is 2.78e-6 m/s).
    pub rain: MetersPerSecond,
    /// The share of the skin that is under water, 0 to 1.
    pub under: f64,
    /// That water's temperature.
    pub water: Kelvin,
}

/// The heat that a kilogram of water takes as it leaves clothes at 20 °C, J.
pub(crate) const VAPOUR: f64 = 2.45e6;
/// What clothes hold when they no longer drip, kg on a square metre of skin for each clo: about their own weight (an
/// estimate).
const HOLDS: f64 = 1.0;
/// A standing person's area from above and from the side, of their skin's, with the 0.725 of it that faces outward.
const SEEN: [f64; 2] = [0.08 * 0.725, 0.3 * 0.725];
/// How fast a drop of 2 mm falls, m/s.
const FALLS: f64 = 6.5;

impl Wet {
    /// Neither rain nor water.
    pub const DRY: Self = Self { rain: MetersPerSecond::new(0.0), under: 0.0, water: Kelvin::STANDARD_AMBIENT };

    /// The rain that lands on a person of skin `area` in air that goes past them at `air`, kg/s.
    fn lands(&self, area: SquareMeters, air: MetersPerSecond) -> f64 {
        let [above, side] = SEEN;
        1_000.0 * self.rain.value().max(0.0) * area.value() * (above + side * air.value().abs() / FALLS)
    }
}

impl Clothing {
    /// The water it holds when it is wet through.
    #[must_use]
    pub fn holds(self, area: SquareMeters) -> Kilograms {
        Kilograms::new(HOLDS * self.insulation.max(0.0) * area.value())
    }

    /// `dt` seconds of `wet` in air that goes past at `air`, with `dried` leaving it meanwhile.
    pub(crate) fn soak(&mut self, wet: &Wet, area: SquareMeters, (air, dried): (MetersPerSecond, Kilograms), dt: f64) {
        let holds = self.holds(area).value();
        if holds > 0.0 {
            let takes = wet.lands(area, air) * (1.0 - self.wetness).max(0.0) * dt;
            self.wetness += (takes - dried.value()) / holds;
        }
        self.wetness = self.wetness.max(wet.under).clamp(0.0, 1.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Workwear on 1.956 m² holds 1.56 kg. In 10 mm/h it takes `2.78 g/m²s × 1.956 × 0.058` = 0.315 g/s in still air and, at
    /// 10 m/s, 2.13 g/s: half wet after `1.565 / 2.13e-3 × ln 2` = 510 s. Wading to a third of the skin soaks a third of it.
    #[test]
    fn rain_soaks_faster_in_a_wind() {
        let (area, wet) = (SquareMeters::new(1.956), Wet { rain: MetersPerSecond::new(0.01 / 3_600.0), ..Wet::DRY });
        let half = |air: f64| {
            let mut clothes = Clothing::WORKWEAR;
            let mut time = 0;
            while clothes.wetness < 0.5 {
                clothes.soak(&wet, area, (MetersPerSecond::new(air), Kilograms::new(0.0)), 1.0);
                time += 1;
            }
            f64::from(time)
        };
        assert!((Clothing::WORKWEAR.holds(area).value() - 1.565).abs() < 1e-3);
        let (still, blown) = (half(0.0), half(10.0));
        assert!((blown / 510.0 - 1.0).abs() < 0.01 && (still / blown - 6.77).abs() < 0.05, "{still} {blown}");
        let mut waded = Clothing::WORKWEAR;
        waded.soak(&Wet { under: 0.33, ..Wet::DRY }, area, (MetersPerSecond::new(0.0), Kilograms::new(0.0)), 1.0);
        assert!((waded.wetness - 0.33).abs() < 1e-12);
    }
}
