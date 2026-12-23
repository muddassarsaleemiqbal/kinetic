//! A fixed round chamber: a ring of driven steel rollers (`docs/decisions.md` §988).

use kn_units::{Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, Pascals, Watts};

use crate::Crop;

/// The chamber. Crop tumbles loose in it until it fills it, and only then does each layer more press the bale on its rollers, so the bale has a soft core and a hard shell.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Chamber {
    /// The radius of the ring its rollers' faces make.
    pub radius: Meters,
    /// Its width.
    pub width: Meters,
    /// How fast its rollers' faces go.
    pub speed: MetersPerSecond,
}

/// What a roller's dent in the bale costs, over its push on it: the bale is kneaded by each as it goes by. Set so that the bale of [`Chamber::BALER`] takes the 37.5 kW peak that D. Tremblay and
/// others measured on a fixed chamber round baler (*Canadian Agricultural Engineering* 39, 1997), over what it runs empty with and its feeding.
const KNEADS: f64 = 0.165;

impl Chamber {
    /// 1.2 m across and 1.2 m wide, its rollers' faces at 1.45 m/s (220 mm rollers at 126 rpm; Fang et al., *BioResources* 14(2):3860, 2019, a baler's rated speed).
    pub const BALER: Self =
        Self { radius: Meters::new(0.6), width: Meters::new(1.2), speed: MetersPerSecond::new(1.45) };

    /// Its volume, m³.
    #[must_use]
    pub fn volume(&self) -> f64 {
        core::f64::consts::PI * self.radius.value() * self.radius.value() * self.width.value()
    }

    /// The density of `mass` of crop in it.
    #[must_use]
    pub fn density(&self, mass: Kilograms) -> KilogramsPerCubicMeter {
        KilogramsPerCubicMeter::new(mass.value() / self.volume().max(1e-9))
    }

    /// What `mass` of `crop` pushes its rollers out with: what the oil that holds its tailgate shut feels.
    #[must_use]
    pub fn pressure(&self, crop: &Crop, mass: Kilograms) -> Pascals {
        crop.pressure(self.density(mass))
    }

    /// What holds the bale's rim back against its rollers.
    #[must_use]
    pub fn drag(&self, crop: &Crop, mass: Kilograms) -> Newtons {
        let face = 2.0 * core::f64::consts::PI * self.radius.value() * self.width.value();
        Newtons::new(KNEADS * self.pressure(crop, mass).value() * face)
    }

    /// The power its rollers take at their speed.
    #[must_use]
    pub fn power(&self, crop: &Crop, mass: Kilograms) -> Watts {
        Watts::new(self.drag(crop, mass).value() * self.speed.value())
    }

    /// The mass of `crop` that comes to `pressure` in it: a full bale, for the pressure its tailgate is set to.
    #[must_use]
    pub fn full(&self, crop: &Crop, pressure: Pascals) -> Kilograms {
        Kilograms::new(crop.density(pressure).value() * self.volume())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What a fixed chamber baler runs empty with, W (ASABE D497.5, table 2).
    const EMPTY: f64 = 2.5e3;
    /// Feeding, W: 10 t/h at the 0.4 kWh/t left for pick-up and rotor (an estimate).
    const FEEDS: f64 = 4.0e3;

    /// Tremblay and others (1997) had a fixed chamber baler take 13.3 kW on the mean of a bale and 37.5 at its end. The end sets one constant here. The mean then follows from hay's own law, by which the power goes up as the bale's mass to the
    /// `1 / 0.24`: at a steady feed the mean of that over a bale is `0.24 / 1.24` of the end's. It comes within a tenth of the 13.3. The standard's mean for 10 t/h is 20.5 kW, ±50 %.
    #[test]
    fn a_bale_takes_a_tenth_of_its_last_power_at_half_its_mass_and_the_measured_mean() {
        let (chamber, hay) = (Chamber::BALER, Crop::HAY);
        let full = chamber.full(&hay, Pascals::new(28.7e3));
        assert!((225.0..240.0).contains(&full.value()), "{full:?}");
        let end = chamber.power(&hay, full).value();
        let half = chamber.power(&hay, Kilograms::new(0.5 * full.value())).value();
        let mean =
            (0..1000).map(|i| chamber.power(&hay, Kilograms::new(full.value() * (f64::from(i) + 0.5) / 1e3)).value());
        let mean = mean.sum::<f64>() / 1e3;
        assert!((mean / (end * 0.24 / 1.24) - 1.0).abs() < 1e-3 && half < 0.06 * end);
        println!("end {:.1} kW, mean {:.1} kW", 1e-3 * (EMPTY + FEEDS + end), 1e-3 * (EMPTY + FEEDS + mean));
        assert!((EMPTY + FEEDS + end - 37.5e3).abs() < 1.0e3);
        assert!((EMPTY + FEEDS + mean - 13.3e3).abs() < 1.33e3);
        assert!((0.5..1.5).contains(&((EMPTY + FEEDS + mean) / (EMPTY + 18e3))));
    }
}
