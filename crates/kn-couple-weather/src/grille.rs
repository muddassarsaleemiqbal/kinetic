//! Snow and glaze on a grille or a set of louvres that air is drawn through (`weather-precip.md` §2.4 and §4): a radiator's, a generator
//! house's, a ventilator's.
//!
//! - **Snow** comes with the air: what hangs in it, times the air's speed through the face, of which the share `1 / v` stays (ISO 12494:2001's
//!   sticking efficiency, as on a [windscreen](crate::screen)). It fills the bars' depth from the front, and what it has filled passes no air.
//! - **Glaze** grows round each blade as on any bar ([`crate::glaze`]) and shuts the gaps from both sides. A shutter's blades freeze
//!   where they stand once it is over [`HOLDS`] thick, the design's millimetre and a half.
//! - **It melts** by the radiator behind it, which glows at its back (black, over all it faces), and by the air through it, which in frost takes
//!   that heat away again as long as there is a way through.
//!   A radiator is only hot once the thermostat has opened, so an idling engine packs its grille in snow that one at work would melt.

use kn_math::det;
use kn_units::{Kelvin, KilogramsPerCubicMeter, KilogramsPerSquareMeter, Meters, MetersPerSecond, Seconds};
use kn_weather_synoptic::{PrecipKind, Sample};

use crate::glaze;

/// Settled driven snow, kg/m³, how fast flakes fall, m/s, and ice's heat of fusion, J/kg.
const PACKED: f64 = 150.0;
const SNOW_FALLS: f64 = 1.2;
const FUSION: f64 = 3.34e5;
const FREEZING: f64 = 273.15;
/// Air's heat, J/(m³·K), and the share of its warmth it leaves on what it is drawn past: `h` = 33 W/(m²·K) by Sieder and Tate's law for a short
/// slot (Nu = 27 at 3 m/s in 10 mm gaps 20 mm deep) over 3 m² of bar a square metre of face.
const AIR: f64 = 1_300.0;
const LEAVES: f64 = 0.03;
/// Stefan and Boltzmann's constant.
const SIGMA: f64 = 5.670_374_419e-8;
/// The glaze that holds a shutter's blades.
pub const HOLDS: Meters = Meters::new(1.5e-3);

/// A grille.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Grille {
    /// The gap between its bars or blades, and how deep they are.
    pub gap: Meters,
    /// How deep they are.
    pub deep: Meters,
    /// A blade's breadth across the air.
    pub blade: Meters,
    snow: KilogramsPerSquareMeter,
    glaze: Meters,
}

impl Grille {
    /// A radiator's: 3 mm bars 10 mm apart and 20 mm deep.
    #[must_use]
    pub const fn radiator() -> Self {
        Self {
            gap: Meters::new(0.010),
            deep: Meters::new(0.020),
            blade: Meters::new(0.003),
            snow: KilogramsPerSquareMeter::new(0.0),
            glaze: Meters::new(0.0),
        }
    }

    /// The snow that falls in `sample` as it hangs in the air; what a wind lifts off the ground comes on top.
    #[must_use]
    pub fn hangs(sample: &Sample) -> KilogramsPerCubicMeter {
        let falls = matches!(sample.kind, PrecipKind::DrySnow | PrecipKind::WetSnow);
        KilogramsPerCubicMeter::new(if falls { sample.rate.value().max(0.0) / SNOW_FALLS } else { 0.0 })
    }

    /// `dt` with air at `air` that holds `snow` drawn through it at `speed`, `behind` it a radiator as warm as that, and `glazes` more glaze on its bars.
    pub fn step(
        &mut self,
        (air, snow): (Kelvin, KilogramsPerCubicMeter),
        speed: MetersPerSecond,
        (behind, glazes): (Kelvin, Meters),
        dt: Seconds,
    ) {
        let (v, dt) = (speed.value().max(0.0), dt.value().max(0.0));
        let sticks = v.min(1.0);
        let full = PACKED * self.deep.value();
        let packed = (self.snow.value() + snow.value().max(0.0) * sticks * dt).min(full);
        let glow = SIGMA * (det::pow(behind.value(), 4.0) - det::pow(FREEZING, 4.0));
        let warm = LEAVES * AIR * v * (1.0 - self.covered()) * (air.value() - FREEZING);
        let melts = (glow + warm).max(0.0) * dt / FUSION;
        self.snow = KilogramsPerSquareMeter::new((packed - melts).max(0.0));
        // What heat is left once the snow has gone goes into the glaze, of which there is a blade's ring for each gap.
        let left = (melts - packed).max(0.0) * FUSION * (self.gap + self.blade).value();
        self.glaze = glaze::melted(self.blade, self.glaze + glazes, left);
    }

    /// The share of it that no air passes, 0 to 1.
    #[must_use]
    pub fn covered(&self) -> f64 {
        let open = (1.0 - self.snow.value() / (PACKED * self.deep.value()))
            * (1.0 - 2.0 * self.glaze.value() / self.gap.value());
        1.0 - open.clamp(0.0, 1.0)
    }

    /// Whether glaze holds its blades where they stand.
    #[must_use]
    pub fn held(&self) -> bool {
        self.glaze.value() > HOLDS.value()
    }

    /// The snow in it, and the glaze on its blades.
    #[must_use]
    pub const fn bears(&self) -> (KilogramsPerSquareMeter, Meters) {
        (self.snow, self.glaze)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const COLD: Kelvin = Kelvin::STANDARD_AMBIENT;

    fn after(air: f64, snow: f64, behind: f64, glazes: f64, minutes: u32) -> Grille {
        let mut grille = Grille::radiator();
        let [air, behind] = [air, behind].map(|t| Kelvin::from_celsius(t).unwrap_or(COLD));
        for _ in 0..60 * minutes {
            let glaze = Meters::new(glazes / 60.0);
            grille.step(
                (air, KilogramsPerCubicMeter::new(snow)),
                MetersPerSecond::new(3.0),
                (behind, glaze),
                Seconds::new(1.0),
            );
        }
        grille
    }

    /// Air at −8 °C and 3 m/s with 5 g/m³ of drifting snow in it leaves 5 g a second on a square metre, and 3 kg fill 20 mm of depth in ten minutes.
    /// A radiator at 85 °C glows `σ (358⁴ − 273⁴)` = 617 W/m² at it, of which the open face's air takes 936: 1 g a second fills it until
    /// `617 − 936 (1 − c)` = 334, 0.70 of it, and no further.
    #[test]
    fn drifting_snow_packs_a_grille_with_a_cold_radiator_behind_it() {
        let idle = after(-8.0, 5e-3, -5.0, 0.0, 5);
        assert!((idle.covered() - 0.5).abs() < 0.01, "{idle:?}");
        assert!(after(-8.0, 5e-3, -5.0, 0.0, 12).covered() > 0.999);
        let works = after(-8.0, 1e-3, 85.0, 0.0, 240);
        assert!((works.covered() - 0.70).abs() < 0.01, "{works:?}");
        assert!(after(-8.0, 1e-3, -5.0, 0.0, 60).covered() > 0.999);
    }

    /// Two millimetres of glaze hold its blades and take 4 of the 10 mm between them; half an hour of air at 5 °C clears it.
    #[test]
    fn glaze_holds_its_blades() {
        let mut iced = after(-3.0, 0.0, -3.0, 0.2e-3, 10);
        assert!(iced.held() && (iced.covered() - 0.4).abs() < 1e-9, "{iced:?}");
        let mild = (Kelvin::from_celsius(5.0).unwrap(), KilogramsPerCubicMeter::new(0.0));
        for _ in 0..1800 {
            iced.step(mild, MetersPerSecond::new(3.0), (mild.0, Meters::ZERO), Seconds::new(1.0));
        }
        assert!(!iced.held() && iced.covered() < 0.1, "{iced:?}");
    }
}
