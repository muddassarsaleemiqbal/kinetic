//! Snow that lies on a smooth sheet: a roof, a bonnet, a truck's box (`weather-precip.md` §2.3).
//!
//! What lies there holds on by its underside, and so what the sheet does decides when it goes.
//!
//! - **Dry**, it holds by friction: fresh snow began to slide on painted metal tipped to 22° ("Snow Friction Coefficient for Commercial Roofing Materials", *Journal of Cold Regions
//!   Engineering*, 2012).
//! - **Wet**, on the water that a warm sheet melts under it, by hardly any: the least that ice showed on eight roofing materials at up to 3 °C was 0.04 (Watanabe and Hirai, *Journal of Snow Engineering
//!   of Japan* 3(2), 1987).
//! - **Frozen on**, once that water has turned to ice, by 25 kPa and more, the least of 135 measurements of ice on glass, steel, membrane and concrete at −4 to −8 °C ("Experimental Study on Shear Strengths of
//!   Ice-Roof Interface", *Frontiers in Earth Science* 10, 2022), many times what any snow weighs: so roofs hold their snow through a frost and let go of all of it at once in a thaw.
//! - **Heat** goes from its underside up into it as snow conducts it, `2.22 (ρ / 917)^1.88 W/(m·K)` (Y.-C. Yen, CRREL Report 81-10, 1981). What the sheet gives over that melts it.

use kn_math::det;
use kn_units::{
    Kelvin, KilogramsPerSquareMeter, KilogramsPerSquareMeterSecond, MetersPerSecondSquared, Pascals, Radians, Seconds,
    WattsPerSquareMeter,
};

use crate::ice::{FREEZING, FUSION};
use crate::snow::{GRAVITY, Snowpack};

/// How dry snow and snow on water hold on painted metal, and ice's grip on glass, Pa.
const DRY: f64 = 0.404;
const WET: f64 = 0.04;
const FROZEN: f64 = 24_600.0;
/// The water under it that floats it, and the most that stays there, kg/m² (estimates: a tenth and three tenths of a millimetre).
const FLOATS: f64 = 0.1;
const HELD: f64 = 0.3;
/// Ice's density, kg/m³, its share in Yen's law and its conductivity there, W/(m·K).
const ICE: f64 = 917.0;
const YEN: (f64, f64) = (2.22, 1.88);

/// Snow on a sheet, per area.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Blanket {
    /// The snow.
    pub pack: Snowpack,
    /// The water between it and the sheet.
    pub under: KilogramsPerSquareMeter,
    /// Whether what was water there has frozen it on.
    pub frozen: bool,
}

impl Blanket {
    /// Snow of `rate` falls on it for `dt` in air at `air`.
    pub fn fall(&mut self, rate: KilogramsPerSquareMeterSecond, air: Kelvin, dt: Seconds) {
        self.pack.fall(rate, air, dt);
    }

    /// `dt` goes by: the pack settles, and the sheet under it gives it `heat` (takes it, if less than nothing). Its water melts there, or freezes it on.
    pub fn step(&mut self, heat: WattsPerSquareMeter, dt: Seconds) {
        self.pack.settle(dt);
        let deep = self.pack.depth().value();
        if deep <= 0.0 {
            *self = Self::default();
            return;
        }
        let conducts = YEN.0 * det::pow((self.pack.density.value() / ICE).min(1.0), YEN.1);
        let up = conducts * (FREEZING - self.pack.temperature.value()) / (0.5 * deep);
        // A cold sheet without water on it cools the snow and does no more.
        let wet = self.under.value() > 0.0;
        if heat.value() <= up && !wet {
            let _ = self.pack.melt(heat, dt);
            return;
        }
        let _ = self.pack.melt(WattsPerSquareMeter::new(up), dt);
        let melts = (heat.value() - up) * dt.value() / FUSION;
        let melts = melts.min(self.pack.water.value());
        self.pack.water = KilogramsPerSquareMeter::new(self.pack.water.value() - melts.max(0.0));
        let under = self.under.value() + melts;
        self.frozen = under <= 0.0 || self.frozen && under < FLOATS;
        self.under = KilogramsPerSquareMeter::new(under.clamp(0.0, HELD));
    }

    /// What it holds on by when pressed on by nothing, and its friction.
    #[must_use]
    pub fn grips(&self) -> (Pascals, f64) {
        if self.frozen {
            return (Pascals::new(FROZEN), DRY);
        }
        let floats = (self.under.value() / FLOATS).min(1.0);
        (Pascals::new(0.0), DRY + (WET - DRY) * floats)
    }

    /// How hard a level sheet may brake or turn before it slides.
    #[must_use]
    pub fn bears(&self) -> MetersPerSecondSquared {
        let (sticks, rubs) = self.grips();
        MetersPerSecondSquared::new(rubs * GRAVITY + sticks.value() / self.pack.water.value().max(1e-6))
    }

    /// Whether it lies still on a sheet that `slope`s so.
    #[must_use]
    pub fn lies(&self, slope: Radians) -> bool {
        let (sin, cos) = (det::sin(slope.value()), det::cos(slope.value()));
        let (sticks, rubs) = self.grips();
        let weighs = self.pack.water.value() * GRAVITY;
        weighs * sin <= rubs * weighs * cos + sticks.value()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const HOUR: Seconds = Seconds::new(3_600.0);

    fn celsius(t: f64) -> Kelvin {
        Kelvin::new(FREEZING + t).unwrap()
    }

    /// 30 kg/m² of a −8 °C night.
    fn night() -> Blanket {
        let mut snow = Blanket::default();
        for _ in 0..10 {
            snow.fall(KilogramsPerSquareMeterSecond::new(3.0 / 3_600.0), celsius(-8.0), HOUR);
        }
        snow
    }

    fn slope(degrees: f64) -> Radians {
        Radians::new(degrees.to_radians())
    }

    /// Dry it lies at 21° and slides at 23°, and holds to 0.404 g of braking.
    #[test]
    fn dry_snow_holds_by_its_friction() {
        let snow = night();
        assert!(snow.lies(slope(21.0)) && !snow.lies(slope(23.0)));
        assert!((snow.bears().value() - 3.96).abs() < 0.01);
    }

    /// 50 W/m² of a cab's heat. Snow of 70.3 kg/m³ and 0.427 m, at −8 °C, takes 0.0178 W/(m·K) × 8 K / 0.213 m = 0.67 W/m² of it; the rest melts a tenth of a millimetre in
    /// 0.1 × 334,000 / 49.3 = 677 s, and then 0.39 m/s² are enough.
    #[test]
    fn a_warm_roof_floats_it_in_eleven_minutes() {
        let mut snow = night();
        let mut time = 0.0_f64;
        while snow.bears().value() > 0.4 && time < 3_600.0 {
            snow.step(WattsPerSquareMeter::new(50.0), Seconds::new(1.0));
            time += 1.0;
        }
        println!("{time} s, {snow:?}, {:.3} m", snow.pack.depth().value());
        assert!((time - 677.0).abs() < 15.0 && !snow.lies(slope(3.0)) && snow.lies(slope(2.0)));
    }

    /// Wet by day and frozen by night, it lies on a roof of 45°, and goes when that thaws again.
    #[test]
    fn a_frost_holds_it_on_a_steep_roof_until_the_thaw() {
        let mut snow = night();
        snow.step(WattsPerSquareMeter::new(20.0), HOUR);
        assert!(!snow.lies(slope(10.0)));
        for _ in 0..12 {
            snow.step(WattsPerSquareMeter::new(-20.0), HOUR);
        }
        assert!(snow.frozen && snow.lies(slope(45.0)), "{snow:?}");
        for _ in 0..4 {
            snow.step(WattsPerSquareMeter::new(20.0), HOUR);
        }
        assert!(!snow.frozen && !snow.lies(slope(10.0)), "{snow:?}");
    }
}
