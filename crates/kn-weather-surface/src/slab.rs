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
//! - **Rain on it** works both ways at once ([`Slab::rains`]). Its water stays in the snow, so the pull rises at once: under 10 mm/h on a
//!   30° slope that is some 42 Pa an hour, where H. Conway and C. F. Raymond measured about 50 (*Journal of Glaciology* 39, 1993). The snow
//!   holds the first of it, three hundredths of its own weight, and what passes that reaches the layer and takes its strength out: its
//!   hardness falls by `e^(−0.18 W)` for water `W` by weight in per cent (K. Takeuchi and others 2007, as Y. Ito and others give it in
//!   *Annals of Glaciology* 53, 2012, who measured a tenth of the hardness left after three and a half hours of rain, at 13 % water), and
//!   strength follows hardness as `H^1.18` (K. Yamanoi and others 2004). Conway and Raymond's slopes went within minutes of the rain
//!   starting and up to 13 hours into it, and were quiet once it had rained 15 hours or more.

use kn_math::det;
use kn_units::{
    Kelvin, KilogramsPerCubicMeter, KilogramsPerSquareMeter, KilogramsPerSquareMeterSecond, Meters, Pascals, Radians,
    Seconds,
};

use crate::snow::{GRAVITY, SETTLE_STEP, fresh_density, viscosity};

/// Ice's density, kg/m³.
const ICE: f64 = 917.0;
/// How much water the snow holds back before any of it passes down, by its own weight, and the most the layer takes, by weight, per cent
/// (Y. Ito and others 2012 found 23 % where an ice layer held the water up).
const HOLDS: f64 = 0.03;
const SOAKED: f64 = 23.0;
/// How a wet layer's hardness falls with its water, per cent by weight, and the power by which its strength follows its hardness.
const DRENCHED: f64 = 0.18;
const FOLLOWS: f64 = 1.18;
/// How thick the layer that would go is taken to be, m: a typical weak layer, and an estimate.
const LAYER: f64 = 0.02;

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
    /// How much liquid water the layer holds, per cent of its own weight.
    pub wet: f64,
    /// How much of the rain the snow over it has taken up, for each square metre, before any reaches the layer.
    pub held: KilogramsPerSquareMeter,
}

impl Slab {
    /// A slope whose next storm falls on firm old snow in air at `air`, so that the storm's own first snow is the layer.
    #[must_use]
    pub fn fresh(slope: Radians, air: Kelvin) -> Self {
        let load = KilogramsPerSquareMeter::new(0.0);
        let dry = KilogramsPerSquareMeter::new(0.0);
        Self { slope, grains: Grains::New, density: fresh_density(air), temperature: air, load, wet: 0.0, held: dry }
    }

    /// What the layer bears in shear.
    #[must_use]
    pub fn strength(&self) -> Pascals {
        let share = self.density.value() / ICE;
        let dry = match self.grains {
            Grains::New => 14.5e3 * det::pow(share, 1.73),
            Grains::Facets => 18.5e3 * det::pow(share, 2.11),
        };
        Pascals::new(dry * self.wetted())
    }

    /// The share of its dry strength that water leaves the layer: its hardness falls by `e^(−0.18 W)`, and its strength follows hardness
    /// as `H^1.18`.
    #[must_use]
    pub fn wetted(&self) -> f64 {
        det::exp(-DRENCHED * FOLLOWS * det::clamp(self.wet, 0.0, SOAKED))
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
        self.falls(rate, dt, false);
    }

    /// `dt` of rain falling at `rate`: the water stays in the snow, so it pulls at once; the snow holds the first of it and what passes that
    /// soaks the layer and takes its strength out.
    pub fn rains(&mut self, rate: KilogramsPerSquareMeterSecond, dt: Seconds) {
        self.falls(rate, dt, true);
    }

    /// `dt` of snow or rain falling at `rate`, the layer settling under what lies on it.
    fn falls(&mut self, rate: KilogramsPerSquareMeterSecond, dt: Seconds, rain: bool) {
        let mut left = det::max(dt.value(), 0.0);
        let cos = det::cos(self.slope.value());
        while left > 0.0 {
            let step = det::min(left, SETTLE_STEP);
            left -= step;
            let fell = det::max(rate.value(), 0.0) * step;
            self.load = KilogramsPerSquareMeter::new(self.load.value() + fell);
            if rain {
                self.soaks(fell);
            }
            let stress = GRAVITY * self.load.value() * cos * cos;
            let grows = stress / viscosity(self.temperature, self.density) * step;
            self.density = KilogramsPerCubicMeter::new(self.density.value() * det::exp(grows));
        }
    }

    /// `fell` kilograms of rain on each square metre: the snow takes up what it can hold and the rest reaches the layer.
    fn soaks(&mut self, fell: f64) {
        let room = det::max(HOLDS * self.load.value() - self.held.value(), 0.0);
        let took = det::min(fell, room);
        self.held = KilogramsPerSquareMeter::new(self.held.value() + took);
        let mass = det::max(self.density.value() * LAYER, 1e-6);
        self.wet = det::min(self.wet + 100.0 * (fell - took) / mass, SOAKED);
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

    /// Rain at 10 mm/h on a 30° slope raises what the snow pulls the layer with by `9.81 · 10 · sin 30° cos 30°`, 42 Pa an hour, where
    /// Conway and Raymond measured some 50. At 13 % water by weight the layer keeps a tenth of its hardness, which is the order of magnitude
    /// Ito and others measured after three and a half hours of rain, and a sixteenth of its strength.
    #[test]
    fn rain_pulls_at_once_and_takes_the_strength_out() {
        let mut slab = Slab::fresh(Radians::new(30.0_f64.to_radians()), Kelvin::from_celsius(-1.0).unwrap());
        let (dry, hour) = (slab.pull().value(), Seconds::new(3_600.0));
        slab.rains(KilogramsPerSquareMeterSecond::new(10.0 / 3_600.0), hour);
        let rose = slab.pull().value() - dry;
        println!("{rose:.0} Pa in the hour, {:.1} % water, {:.3} of its strength left", slab.wet, slab.wetted());
        assert!((rose - 42.0).abs() < 2.0, "{rose}");
        let wetted = Slab { wet: 13.0, ..slab };
        println!("{:.3} of its hardness, {:.3} of its strength", det::exp(-DRENCHED * 13.0), wetted.wetted());
        assert!((det::exp(-DRENCHED * 13.0) - 0.0963).abs() < 0.001 && (wetted.wetted() - 0.0631).abs() < 0.001);
        assert!((Slab { wet: 0.0, ..slab }.wetted() - 1.0).abs() < 1e-12);
    }

    /// A slope that holds a whole day's slow snow, 36 kg of it on each square metre, lets go within hours of rain on it, inside the 13 hours
    /// Conway and Raymond saw cycles run to: the snow holds the first three hundredths of its own weight in water, about 1.1 kg, and what
    /// passes that soaks the layer. A drizzle the snow can hold all of never reaches the layer at all.
    #[test]
    fn rain_lets_a_slab_go_within_the_hours_measured() {
        let mut slab = cold();
        slab.snows(KilogramsPerSquareMeterSecond::new(1.5 / 3_600.0), Seconds::new(24.0 * 3_600.0));
        assert!(slab.holds() > 1.0, "{}", slab.holds());
        let (dry, mut went) = (slab.holds(), None);
        for minute in 1..=15 * 60 {
            slab.rains(KilogramsPerSquareMeterSecond::new(5.0 / 3_600.0), Seconds::new(60.0));
            if slab.holds() < 1.0 && went.is_none() {
                went = Some(f64::from(minute) / 60.0);
            }
            if minute % 180 == 0 {
                println!("{:.0} h: {:.1} % water, holds {:.2}", f64::from(minute) / 60.0, slab.wet, slab.holds());
            }
        }
        println!("held {dry:.2} dry, went after {went:.1?} h of rain");
        assert!(matches!(went, Some(h) if (0.1..13.0).contains(&h)), "{went:?}");
        let mut thick = cold();
        thick.snows(KilogramsPerSquareMeterSecond::new(1.5 / 3_600.0), Seconds::new(24.0 * 3_600.0));
        for _ in 0..60 {
            thick.rains(KilogramsPerSquareMeterSecond::new(0.2 / 3_600.0), Seconds::new(60.0));
        }
        println!("{:.2} % water under a drizzle", thick.wet);
        assert!(thick.wet.abs() < 1e-9 && thick.held.value() > 0.0);
    }
}
