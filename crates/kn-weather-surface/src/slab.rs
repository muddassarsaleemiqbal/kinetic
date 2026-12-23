//! Snow that lets go of a slope: a slab avalanche's start (`weather-precip.md` §2.3).
//!
//! What falls in a storm lies on a layer that has not yet settled. As it falls its weight pulls that layer down the slope harder, and at the same time presses it denser and so stronger. A quick
//! fall loads it faster than it strengthens and the slab goes; as much snow over a longer time stays (H. Conway and C. Wilbour, *Cold Regions Science and Technology* 30,
//! 1999).
//!
//! - **The layer's strength** goes by its density, as shear frames measured it (J. B. Jamieson and C. D. Johnston, *Annals of Glaciology* 32, 2001): `14.5 kPa (ρ / ρ_ice)^1.73` for new and rounded
//!   grains, `18.5 kPa (ρ / ρ_ice)^2.11` for facets and depth hoar, the sugar snow of a long cold spell that later storms bury.
//! - **It settles** under the whole weight on it by [`Snowpack`](crate::Snowpack)'s viscosity.
//! - **Somebody on the slope** adds what P. M. B. Föhn has for a skier (International Association of Hydrological Sciences 162, 1987): much under a thin slab and little under a thick one.

use kn_math::det;
use kn_units::{
    Kelvin, KilogramsPerCubicMeter, KilogramsPerSquareMeter, KilogramsPerSquareMeterSecond, Meters, Pascals, Radians,
    Seconds,
};

use crate::snow::{GRAVITY, SETTLE_STEP, fresh_density, viscosity};

/// Ice's density, kg/m³.
const ICE: f64 = 917.0;
/// A skier's weight over the length of their skis, N/m, and the angle from the snow's surface at which it shears a layer below most, rad (Föhn 1987: 500 N/m; 54° on a slope of
/// 38°).
const SKIER: f64 = 500.0;
const MOST: f64 = 0.942;

/// The grains of the layer a slab would go on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Grains {
    /// New snow, still settling.
    New,
    /// Facets or depth hoar, that a cold spell made.
    Facets,
}

/// Snow on a slope, over the layer it would go on.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Slab {
    /// How steep the slope is.
    pub slope: Radians,
    /// The layer's grains, its density and its temperature.
    pub grains: Grains,
    /// Its density.
    pub density: KilogramsPerCubicMeter,
    /// Its temperature.
    pub temperature: Kelvin,
    /// The snow on it, for each square metre of the map.
    pub load: KilogramsPerSquareMeter,
}

impl Slab {
    /// A slope whose next storm falls on firm old snow in air at `air`, so that the storm's own first snow is the layer.
    #[must_use]
    pub fn fresh(slope: Radians, air: Kelvin) -> Self {
        let load = KilogramsPerSquareMeter::new(0.0);
        Self { slope, grains: Grains::New, density: fresh_density(air), temperature: air, load }
    }

    /// What the layer bears in shear.
    #[must_use]
    pub fn strength(&self) -> Pascals {
        let share = self.density.value() / ICE;
        Pascals::new(match self.grains {
            Grains::New => 14.5e3 * det::pow(share, 1.73),
            Grains::Facets => 18.5e3 * det::pow(share, 2.11),
        })
    }

    /// What the snow on it pulls it down the slope with.
    #[must_use]
    pub fn pull(&self) -> Pascals {
        let (sin, cos) = det::sin_cos(self.slope.value());
        Pascals::new(GRAVITY * self.load.value() * sin * cos)
    }

    /// How many times over it holds: below 1 it goes.
    #[must_use]
    pub fn holds(&self) -> f64 {
        self.strength().value() / det::max(self.pull().value(), 1e-9)
    }

    /// The same with somebody on skis on a slab `deep` thick, measured upright.
    #[must_use]
    pub fn holds_a_skier(&self, deep: Meters) -> f64 {
        let (sin, cos) = det::sin_cos(MOST);
        let slope = self.slope.value();
        let thick = det::max(deep.value() * det::cos(slope), 0.01);
        let more = 2.0 * SKIER * cos * sin * sin * det::sin(MOST + slope) / (core::f64::consts::PI * thick);
        self.strength().value() / det::max(self.pull().value() + more, 1e-9)
    }

    /// `dt` of snow falling at `rate`, the layer settling under what lies on it.
    pub fn snows(&mut self, rate: KilogramsPerSquareMeterSecond, dt: Seconds) {
        let mut left = det::max(dt.value(), 0.0);
        let cos = det::cos(self.slope.value());
        while left > 0.0 {
            let step = det::min(left, SETTLE_STEP);
            left -= step;
            self.load = KilogramsPerSquareMeter::new(self.load.value() + det::max(rate.value(), 0.0) * step);
            let stress = GRAVITY * self.load.value() * cos * cos;
            let grows = stress / viscosity(self.temperature, self.density) * step;
            self.density = KilogramsPerCubicMeter::new(self.density.value() * det::exp(grows));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn storm(slab: &mut Slab, millimetres: f64, hours: u32) -> Option<u32> {
        (0..hours * 60).find(|_| {
            slab.snows(KilogramsPerSquareMeterSecond::new(millimetres / 3_600.0), Seconds::new(60.0));
            slab.holds() < 1.0
        })
    }

    fn cold() -> Slab {
        Slab::fresh(Radians::new(38.0_f64.to_radians()), Kelvin::from_celsius(-8.0).unwrap())
    }

    /// At −8 °C new snow lies at 70.3 kg/m³ and bears `14,500 (70.3 / 917)^1.73`, 170 Pa. On 38°, 30 kg/m² pull it with `9.81 · 30 · 0.485`, 143 Pa.
    #[test]
    fn a_layer_bears_and_is_pulled_as_by_hand() {
        let slab = Slab { load: KilogramsPerSquareMeter::new(30.0), ..cold() };
        println!("{:.2} kg/m3, {:.1} Pa, {:.1} Pa", slab.density.value(), slab.strength().value(), slab.pull().value());
        assert!((slab.density.value() - 70.3).abs() < 0.1);
        assert!((slab.strength().value() - 170.0).abs() < 2.0 && (slab.pull().value() - 142.7).abs() < 0.5);
        // A skier 0.43 m over it upright, 0.336 across the slab: `1000 cos 54° sin² 54° sin 92° / 0.336 π`, 364 Pa more.
        let skied = slab.holds_a_skier(Meters::new(0.427));
        println!("holds {:.2}, with a skier {skied:.2}", slab.holds());
        assert!((skied - 170.0 / (142.7 + 364.0)).abs() < 0.01);
    }

    /// A storm of 5 mm of water an hour brings the slope down within the day; one of 1.5 mm an hour leaves as much snow on it, over a longer time, and it stays.
    #[test]
    fn a_quick_storm_brings_it_down_and_a_slow_one_does_not() {
        let mut quick = cold();
        let when = storm(&mut quick, 5.0, 24);
        println!("{when:?} min, {:.0} kg/m2, {:.0} kg/m3", quick.load.value(), quick.density.value());
        assert!(when.is_some_and(|m| (6 * 60..18 * 60).contains(&m)));
        let mut slow = cold();
        let mut least = f64::MAX;
        while slow.load < quick.load * 1.5 {
            slow.snows(KilogramsPerSquareMeterSecond::new(1.5 / 3_600.0), Seconds::new(600.0));
            least = least.min(slow.holds());
        }
        println!("the slow one holds {least:.2} times over at the least, with {:.0} kg/m2", slow.load.value());
        assert!(least > 1.05);
    }

    /// Facets left by a cold spell at 180 kg/m³ bear 597 Pa: 1.2 m of slab at 110 kg/m³ goes on them, though it is slower than what settled new snow bears.
    #[test]
    fn a_buried_weak_layer_goes_under_less() {
        let facets = Slab { grains: Grains::Facets, density: KilogramsPerCubicMeter::new(180.0), ..cold() };
        let rounded = Slab { grains: Grains::New, ..facets };
        println!("{:.0} against {:.0} Pa", facets.strength().value(), rounded.strength().value());
        assert!(
            (facets.strength().value() - 597.0).abs() < 6.0
                && rounded.strength().value() > 1.4 * facets.strength().value()
        );
    }
}
