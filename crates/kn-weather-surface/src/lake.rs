//! Ice on a lake: when it comes, how fast it grows under its snow, and how it goes.
//!
//! - **Cooling.** A lake cools all through to 4 °C, where fresh water is heaviest; from there on its top floats and goes on to
//!   freezing by itself. Its surface gives the air 20 W/m² for each kelvin between them (G. D. Ashton, "Thin ice growth", *Water Resources
//!   Research* 25(3), 1989).
//! - **Growth** is Stefan's: the ice's heat of fusion leaves through the ice, the snow on it and the air's own film, one behind the
//!   other: `ρ L dh/dt = (T_f − T_a) / (h/k_i + h_s/k_s + 1/H)`. Over a step in which the air and the snow hold still that has the exact answer
//!   used here. Snow lets through a tenth of what ice does and less: under it a lake freezes slowly.
//! - **Snow ice.** Ice floats `ρ_w − ρ_i` a metre out of the water, 83 kg/m². Snow heavier than that sinks it, water comes up through its
//!   cracks and soaks the lowest of the snow, and that slush freezes from above, sooner than the ice below grows: only its pores' water has to.
//! - **Thaw** takes the snow first and the ice from above, by the same 20 W/m² and the sunlight the surface takes in.
//!
//! Left out: currents under it, and the ice's rotting in the spring sun.

use kn_math::det;
use kn_units::{Kelvin, KilogramsPerCubicMeter, KilogramsPerSquareMeter, Meters, Seconds, WattsPerSquareMeter};

/// Water's freezing point and the temperature it is heaviest at, K.
const FREEZING: f64 = 273.15;
const HEAVIEST: f64 = 277.13;
/// Water's and ice's densities, kg/m³, water's heat capacity, J/(kg·K), ice's heat of fusion, J/kg, and its conductivity, W/(m·K).
const WATER: f64 = 1_000.0;
const ICE: f64 = 917.0;
const CAPACITY: f64 = 4_200.0;
const FUSION: f64 = 334e3;
const CONDUCTS: f64 = 2.2;
/// The heat a square metre gives the air for each kelvin between them, W/(m²·K).
const FILM: f64 = 20.0;
/// How deep the top goes that cools on past 4 °C, m: an estimate; wind stirs it deeper on a big lake than on a pond.
const TOP: f64 = 1.0;
/// The share of sunlight that bare ice, and snow, take in: an estimate for clear ice, and old snow's.
const TAKES: [f64; 2] = [0.6, 0.3];

/// A lake's water and its ice.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LakeIce {
    /// How deep the lake is on the whole.
    pub depth: Meters,
    /// Its water: all of it over 4 °C, and its top under that.
    pub water: Kelvin,
    /// The ice on it.
    pub ice: Meters,
    /// The snow on the ice, by its water.
    pub snow: KilogramsPerSquareMeter,
    /// How dense that snow lies: some 300 kg/m³ once the wind over a lake has packed it.
    pub packed: KilogramsPerCubicMeter,
    /// How thick the soaked snow lies between it and the ice.
    pub slush: Meters,
}

/// The conductivity of snow of `density`, W/(m·K): `2.22 (ρ / ρ_ice)^1.88` (Y.-C. Yen, CRREL Report 81-10, 1981).
fn snow_conducts(density: f64) -> f64 {
    2.22 * det::pow(det::clamp(density, 50.0, ICE) / ICE, 1.88)
}

impl LakeIce {
    /// An open lake `depth` deep, its water at `water`.
    #[must_use]
    pub const fn open(depth: Meters, water: Kelvin) -> Self {
        let snow = KilogramsPerSquareMeter::new(0.0);
        Self {
            depth,
            water,
            ice: Meters::new(0.0),
            snow,
            packed: KilogramsPerCubicMeter::new(300.0),
            slush: Meters::new(0.0),
        }
    }

    /// `dt` under air at `air` and `sun` on it, `snows` more snow on it, which melts where it falls on open water.
    pub fn step(&mut self, air: Kelvin, sun: WattsPerSquareMeter, snows: KilogramsPerSquareMeter, dt: Seconds) {
        let (warm, dt) = (air.value() - FREEZING, det::max(dt.value(), 0.0));
        if self.ice.value() <= 0.0 {
            self.open_water(air.value(), sun.value(), dt);
            return;
        }
        self.snow += snows;
        let takes = if self.snow.value() > 0.0 { TAKES[1] } else { TAKES[0] };
        let melts = (det::max(warm, 0.0) * FILM + if warm > 0.0 { takes * sun.value() } else { 0.0 }) * dt / FUSION;
        let snow = det::min(melts, self.snow.value());
        self.snow -= KilogramsPerSquareMeter::new(snow);
        let ice = self.ice.value() - (melts - snow) / ICE;
        if ice <= 0.0 {
            self.ice = Meters::new(0.0);
            (self.snow, self.slush) = (KilogramsPerSquareMeter::new(0.0), Meters::new(0.0));
            return;
        }
        self.ice = Meters::new(ice);
        let packed = self.packed.value();
        let floods = det::max(self.snow.value() - (WATER - ICE) * ice, 0.0);
        self.snow -= KilogramsPerSquareMeter::new(floods);
        self.slush += Meters::new(floods / packed);
        let dt = self.freeze_slush(det::max(-warm, 0.0), dt);
        let ice = self.ice.value();
        // All that lies over the ice, as so much ice: `h² + 2 h k R` grows evenly.
        let over = CONDUCTS * self.blankets();
        let grown = 2.0 * CONDUCTS * det::max(-warm, 0.0) * dt / (ICE * FUSION);
        self.ice = Meters::new(det::sqrt((ice + over) * (ice + over) + grown) - over);
    }

    /// What the snow and the air's film hold the cold off with, m²·K/W.
    fn blankets(&self) -> f64 {
        let packed = self.packed.value();
        self.snow.value() / packed / snow_conducts(packed) + 1.0 / FILM
    }

    /// Freezes the slush in air `cold` K under freezing for as much of `dt` as that takes; the time left, s.
    fn freeze_slush(&mut self, cold: f64, dt: f64) -> f64 {
        let slush = self.slush.value();
        if slush <= 0.0 {
            return dt;
        }
        // Its pores' water alone has to freeze.
        let holds = FUSION * WATER * (1.0 - self.packed.value() / ICE);
        let rate = cold / (self.blankets() * holds);
        let froze = det::min(rate * dt, slush);
        self.slush -= Meters::new(froze);
        self.ice += Meters::new(froze);
        if rate > 0.0 { dt - froze / rate } else { 0.0 }
    }

    /// `dt` of open water.
    fn open_water(&mut self, air: f64, sun: f64, dt: f64) {
        let mut left = (FILM * (self.water.value() - air) - 0.9 * sun) * dt;
        let mut now = self.water.value();
        // Down to 4 °C with all of it, and from there with its top.
        for (deep, down_to) in [(self.depth.value(), HEAVIEST), (det::min(TOP, self.depth.value()), FREEZING)] {
            let holds = WATER * CAPACITY * det::max(deep, 0.01);
            if left > 0.0 && now > down_to {
                let takes = det::min(left, (now - down_to) * holds);
                (left, now) = (left - takes, now - takes / holds);
            } else if left < 0.0 && (now >= HEAVIEST) == (down_to >= HEAVIEST) {
                (left, now) = (0.0, now - left / holds);
            }
        }
        self.water = Kelvin::new(now).unwrap_or(self.water);
        if left > 0.0 && now <= FREEZING {
            self.ice = Meters::new(left / (ICE * FUSION));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DARK: WattsPerSquareMeter = WattsPerSquareMeter::new(0.0);
    const NONE: KilogramsPerSquareMeter = KilogramsPerSquareMeter::new(0.0);

    /// `days` at `celsius` in hours, `snows` kg/m² falling each day.
    fn days(lake: &mut LakeIce, days: u32, celsius: f64, snows: f64) {
        let air = Kelvin::from_celsius(celsius).unwrap();
        for _ in 0..days * 24 {
            lake.step(air, DARK, KilogramsPerSquareMeter::new(snows / 24.0), Seconds::new(3_600.0));
        }
    }

    /// Thirty days at −10 °C on ice just made: by hand `√(R² + 2 k ΔT t / ρ L) − R`, `R` the air film's 0.11 m of ice, is 0.51 m, and
    /// 29.6 mm for each root of a degree day, where 27 are measured on wind-swept lakes without snow and 17 to 24 on ones with (U.S. Army Corps of
    /// Engineers, *Ice Engineering*, EM 1110-2-1612, table 2-1). Half a centimetre of water as snow a week
    /// brings it into those.
    #[test]
    fn it_grows_as_stefan_has_it_and_slower_under_snow() {
        let mut lake = LakeIce::open(Meters::new(5.0), Kelvin::new(FREEZING).unwrap());
        days(&mut lake, 30, -10.0, 0.0);
        let hand = (0.11_f64.powi(2) + 2.0 * 2.2 * 10.0 * 30.0 * 86_400.0 / (917.0 * 334e3)).sqrt() - 0.11;
        println!("{:.3} m bare, {hand:.3} by hand", lake.ice.value());
        assert!((lake.ice.value() / hand - 1.0).abs() < 0.01);
        assert!((0.024..0.030).contains(&(hand / 300.0_f64.sqrt())));
        let mut snowed = LakeIce::open(Meters::new(5.0), Kelvin::new(FREEZING).unwrap());
        days(&mut snowed, 30, -10.0, 0.7);
        println!("{:.3} m under {:.0} kg/m² of snow, {snowed:?}", snowed.ice.value(), snowed.snow.value());
        assert!((0.017..0.024).contains(&(snowed.ice.value() / 300.0_f64.sqrt())), "{snowed:?}");
    }

    /// A 5 m lake at 10 °C under air at −5 °C: 123 MJ/m² to 4 °C at some 240 W/m² takes six days, and its top metre another two;
    /// then it freezes. A thaw at 5 °C melts 26 mm a day, `H ΔT / ρ L`.
    #[test]
    fn it_cools_all_through_then_its_top_freezes_and_thaws_again() {
        let mut lake = LakeIce::open(Meters::new(5.0), Kelvin::from_celsius(10.0).unwrap());
        let mut hours = 0;
        while lake.ice.value() <= 0.0 && hours < 1_000 {
            lake.step(Kelvin::from_celsius(-5.0).unwrap(), DARK, NONE, Seconds::new(3_600.0));
            hours += 1;
        }
        println!("ice after {:.1} days", f64::from(hours) / 24.0);
        assert!((7.0..10.0).contains(&(f64::from(hours) / 24.0)));
        lake.ice = Meters::new(0.2);
        days(&mut lake, 1, 5.0, 0.0);
        assert!((0.2 - lake.ice.value() - 20.0 * 5.0 * 86_400.0 / (917.0 * 334e3)).abs() < 1e-9);
        days(&mut lake, 10, 5.0, 0.0);
        assert!(lake.ice.value() == 0.0 && lake.snow == NONE);
    }
}
