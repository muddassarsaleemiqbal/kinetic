//! The water in a vehicle's compressed air, and the ice it leaves in its valves (`weather-precip.md` §7's table; `kn_net_fluid`'s [`Dryer`] and
//! [`Moisture`] are the laws).
//!
//! A compressor squeezes the day's damp into its wet tank: at 8 bar the air holds a ninth of the vapour it held outside, and the rest lies there as water.
//! A dryer takes it out first, and gives it back to a little dried air each time the governor unloads. With its cartridge spent, the wet tank fills until the water
//! stands at its outlet and goes on to the circuits' tanks, and from them to the valves.
//!
//! **At a valve** the air expands and cools by [`CHILL`], and what it can then no longer carry stays there; dry air takes it away again. On the road the valves
//! stay a little damp. Left out in the frost that water freezes, and ice of [`PLUGS`] shuts a valve altogether: a brake that does not come on, or one that does not come off,
//! until it has thawed.
//!
//! These are books beside the air's own network: they are told what crossed each place, and give the share of each valve that is still clear.

use kn_math::det;
use kn_net_fluid::{Dryer, Moisture, mixing_ratio, saturation};
use kn_units::{Kelvin, Kilograms, Pascals, Seconds};

use crate::tank_air::Outside;

/// How much air cools as it expands through a valve, K, the most water a valve's body keeps, kg, and the ice that shuts it, kg: the passages of a relay
/// valve hold some 2 cm³ (estimates).
const CHILL: f64 = 10.0;
const KEEPS: f64 = 4e-3;
const PLUGS: f64 = 2e-3;
/// How long a valve's water takes to freeze, and its ice to melt, s (estimate: a kilogram of aluminium in moving air).
const FREEZES: f64 = 1_800.0;
/// How much warmer than the air outside the compressor's air reaches the dryer, K (estimate of some metres of line).
const WARMER: f64 = 15.0;
/// The water that lies in a tank under its outlet, kg (estimate of a 20 L one lying down).
const SUMP: f64 = 0.4;

/// One circuit's tank and the valve it feeds.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct Circuit {
    tank: Moisture,
    /// The water and the ice in its valve, kg.
    water: f64,
    ice: f64,
}

impl Circuit {
    /// Its valve's water freezes, or its ice melts, over `dt` at `t`.
    fn settle(&mut self, t: Kelvin, dt: Seconds) {
        let settles = 1.0 - det::exp(-dt.value() / FREEZES);
        if t.value() < 273.15 {
            let frozen = self.water * settles;
            (self.water, self.ice) = (self.water - frozen, self.ice + frozen);
        } else {
            let thawed = self.ice * settles;
            (self.water, self.ice) = (det::min(self.water + thawed, KEEPS), self.ice - thawed);
        }
    }
}

/// The air that crossed each place over a step.
#[derive(Clone, Copy, Debug)]
pub struct Crossed<'a> {
    /// Into the wet tank from the compressor.
    pub made: Kilograms,
    /// For each circuit: into its tank from the wet one, and out of it through its valve.
    pub circuits: &'a [[Kilograms; 2]],
    /// What the wet tank holds, and each circuit's.
    pub wet: Kilograms,
    /// What each circuit's tank holds.
    pub held: &'a [Kilograms],
    /// The system's gauge pressure.
    pub pressure: Pascals,
    /// Whether the governor has unloaded the compressor.
    pub unloaded: bool,
}

/// The water in a vehicle's air.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WetAir {
    /// Its dryer's cartridge; none where it has none, or one whose beads are oiled and take nothing.
    pub dryer: Option<Dryer>,
    /// The dried air kept back to blow through the cartridge each time the compressor is unloaded.
    pub purge: Kilograms,
    wet: Moisture,
    circuits: Vec<Circuit>,
    was: bool,
}

/// What a kilogram of air at `t` and an absolute `p` can carry, kg.
fn most(t: Kelvin, p: Pascals) -> f64 {
    mixing_ratio(saturation(t), p)
}

/// `t` moved by `by` K.
fn moved(t: Kelvin, by: f64) -> Kelvin {
    Kelvin::new(t.value() + by).unwrap_or(t)
}

impl WetAir {
    /// A dry system of `circuits` circuits behind `dryer`, `purge` of air blown back through it at a time.
    #[must_use]
    pub fn new(circuits: usize, dryer: Option<Dryer>, purge: Kilograms) -> Self {
        Self { dryer, purge, wet: Moisture::default(), circuits: vec![Circuit::default(); circuits], was: false }
    }

    /// A step of `dt` in the air `outside`, which the tanks and valves are as cold as.
    pub fn step(&mut self, air: &Crossed, outside: &Outside, dt: Seconds) {
        let t = outside.temperature;
        let p = Pascals::new(air.pressure.value() + outside.pressure.value());
        let mut ratio = outside.ratio();
        if let Some(dryer) = &mut self.dryer {
            let line = moved(t, WARMER);
            // What condenses in the line on the way to it is blown out of its sump with the purge.
            ratio = dryer.dry(air.made, det::min(ratio, most(line, p)), p, line);
            if air.unloaded && !self.was {
                dryer.purge(self.purge, ratio, outside.pressure, line);
            }
        }
        self.was = air.unloaded;
        let drawn: f64 = air.circuits.iter().map(|c| c[0].value()).sum();
        self.wet.step((air.made, ratio), (Kilograms::new(drawn), air.wet), p, t);
        let carries = det::min(self.wet.vapour().value() / air.wet.value().max(1e-9), most(t, p));
        // What stands over the wet tank's outlet goes with the air, to each circuit by its share of it.
        let over = if drawn > 0.0 { self.wet.pour(SUMP).value() } else { 0.0 };
        let chilled = most(moved(t, -CHILL), p);
        for ((c, [came, went]), held) in self.circuits.iter_mut().zip(air.circuits).zip(air.held) {
            let carried = came.value() * carries + if drawn > 0.0 { over * came.value() / drawn } else { 0.0 };
            let with = if came.value() > 0.0 { carried / came.value() } else { 0.0 };
            c.tank.step((*came, with), (*went, *held), p, t);
            let leaves = det::min(c.tank.vapour().value() / held.value().max(1e-9), most(t, p));
            let slug = if went.value() > 0.0 { c.tank.pour(SUMP).value() } else { 0.0 };
            c.water = det::clamp(c.water + went.value() * (leaves - chilled) + slug, 0.0, KEEPS);
            c.settle(t, dt);
        }
    }

    /// Stands for `dt` in air at `t`, its compressor off: a night in the yard.
    pub fn stand(&mut self, t: Kelvin, dt: Seconds) {
        self.circuits.iter_mut().for_each(|c| c.settle(t, dt));
    }

    /// Leaves every valve as wet as it can be, as weeks on a spent dryer do.
    pub fn drench(&mut self) {
        self.circuits.iter_mut().for_each(|c| c.water = KEEPS);
    }

    /// The share of circuit `k`'s valve that ice has left clear, 0 to 1.
    #[must_use]
    pub fn clear(&self, k: usize) -> f64 {
        self.circuits.get(k).map_or(1.0, |c| det::clamp(1.0 - c.ice / PLUGS, 0.0, 1.0))
    }

    /// The ice in circuit `k`'s valve.
    #[must_use]
    pub fn ice(&self, k: usize) -> Kilograms {
        Kilograms::new(self.circuits.get(k).map_or(0.0, |c| c.ice))
    }

    /// The water lying in the wet tank and in the circuits' tanks together.
    #[must_use]
    pub fn lies(&self) -> (Kilograms, Kilograms) {
        (self.wet.liquid(), Kilograms::new(self.circuits.iter().map(|c| c.tank.liquid().value()).sum()))
    }

    /// Opens every tank's drain, and gives what ran out: nothing in the frost, when it has frozen where it lies.
    pub fn drain(&mut self, outside: Kelvin) -> Kilograms {
        if outside.value() < 273.15 {
            return Kilograms::ZERO;
        }
        let circuits: f64 = self.circuits.iter_mut().map(|c| c.tank.drain().value()).sum();
        Kilograms::new(self.wet.drain().value() + circuits)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn weather(celsius: f64, humidity: f64) -> Outside {
        Outside { pressure: Pascals::new(101_325.0), temperature: Kelvin::from_celsius(celsius).unwrap(), humidity }
    }

    /// Days of eight hours' work and nights: a stop a minute takes 85 g of air at 8 bar, the governor cycling every three. Gives the water left lying and the
    /// clear share of the rear valve in the morning.
    fn days(mut air: WetAir, n: u32, day: &Outside, night: &Outside) -> (f64, f64, WetAir) {
        let kg = Kilograms::new;
        let tanks = [kg(0.6); 3];
        for _ in 0..n {
            for minute in 0..480u32 {
                let circuits = [[kg(0.030), kg(0.030)], [kg(0.045), kg(0.045)], [kg(0.010), kg(0.010)]];
                let c = Crossed {
                    made: kg(0.085),
                    circuits: &circuits,
                    wet: kg(0.2),
                    held: &tanks,
                    pressure: Pascals::from_bar(8.0),
                    unloaded: minute % 3 == 2,
                };
                air.step(&c, day, Seconds::new(60.0));
            }
            air.stand(night.temperature, Seconds::new(36_000.0));
        }
        (air.lies().0.value(), air.clear(1), air)
    }

    /// By hand: at 6 °C and 85 % the air outside carries 4.9 g a kilogram and at 8 bar 0.65, so the 41 kg a day's stops take leave 174 g in the wet tank. The
    /// valve keeps what 10 K of chill takes out of its 22 kg, 0.34 g a kilogram, up to its 4 g, and a night at −15 °C shuts it. Behind a dryer nothing lies anywhere and nothing
    /// freezes; and a warm noon opens the valve again.
    #[test]
    fn a_spent_dryer_freezes_the_valves_in_a_night() {
        let (day, night) = (weather(6.0, 0.85), weather(-15.0, 0.85));
        let bare = WetAir::new(3, None, Kilograms::ZERO);
        let (lies, clear, mut iced) = days(bare, 1, &day, &night);
        println!(
            "{:.0} g in the wet tank, the rear valve {clear:.2} clear, {:.1} g of ice",
            1e3 * lies,
            1e3 * iced.ice(1).value()
        );
        assert!((lies - 0.174).abs() < 0.01 && clear <= 0.0);
        assert!(iced.drain(night.temperature).value() <= 0.0);
        let beads = Dryer::new(Kilograms::new(0.2));
        let (dry, open, _) = days(WetAir::new(3, Some(beads), Kilograms::new(0.05)), 5, &day, &night);
        println!("with a dryer {:.1} g and {open:.2} clear", 1e3 * dry);
        assert!(dry < 1e-6 && open >= 1.0);
        let (.., mut thawed) = days(iced, 1, &day, &day);
        println!("the next mild day {:.2} clear", thawed.clear(1));
        assert!(thawed.clear(1) > 0.99 && thawed.drain(day.temperature).value() > 0.3);
    }
}
