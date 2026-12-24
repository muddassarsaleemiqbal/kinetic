//! A heater that burns the vehicle's own fuel, for a cab whose engine stands (`docs/catalogue/thermal.md`, `heater_fuel`).
//!
//! A fan blows air into a small burner, a pump ticks fuel onto a mesh in it, and a pin glows until the burner is hot enough to go on by itself. The gas gives most of its heat to a finned casting, and a second wheel of the
//! same fan blows the cab's air over that.
//!
//! - **Its start** takes some three minutes and a hundred watts. A flame that does not come leaves raw fuel in the mesh, and after three tries it locks itself out.
//! - **Soot** comes from what burns in a cold burner and with too little air: each start, and hours at its lowest. A hot burner takes it off again. What is left narrows the gas's way, so the next flame has less air and soots
//!   more: a heater that only ever makes short runs chokes, and one that is run flat out now and then does not.
//! - **It minds itself:** it stops where its battery sags, where its casting overheats because its air is blocked, and runs its fan on until its burner is cold.

use kn_units::{Kelvin, Kilograms, Seconds, Volts, Watts};

/// Diesel's heat, J/kg, and what air a kilogram burns with, kg.
const HEAT: f64 = 42.7e6;
const AIR: f64 = 14.5;
/// What the burner and the casting hold, J/K (**estimates**: 0.22 kg of steel, 1.6 kg of aluminium).
const HOLDS: (f64, f64) = (110.0, 1_450.0);
/// The share of its heat that a flame leaves in the burner, and how freely that gives it to the casting, W/K.
const KEEPS: (f64, f64) = (0.24, 0.80);
/// The burner's temperatures, K: what holds a flame without its pin, and what burns soot off.
const STAYS: f64 = 480.0;
const CLEANS: f64 = 780.0;
/// The pin: its power, W, and how long it takes to glow, s.
const PIN: (f64, f64) = (95.0, 25.0);
/// Soot, a share of the fuel: hot with enough air, and cold.
const SOOTS: (f64, f64) = (2.0e-5, 1.6e-2);
/// How fast a burner at full heat burns it off, 1/s, and what chokes the gas's way by half, kg.
const OFF: f64 = 1.0 / 1_800.0;
const CHOKES: f64 = 0.030;
/// What it does by the clock, s: its fan before the start, its pin before the fuel, what it waits for a flame, and its fan after.
const CLOCK: [f64; 4] = [15.0, 40.0, 120.0, 180.0];
/// Its tries, the casting's most, K, and what it lets its supply sag to for how long, a share of rated and s.
const TRIES: u8 = 3;
const HOTTEST: f64 = 520.0;
const SAGS: (f64, f64) = (0.875, 20.0);
/// The share of its rated supply under which its electronics, its pump and its fan all stand still (estimate).
const DEAD: f64 = 0.3;

/// A make of heater.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FuelHeaterSpec {
    /// Its fuel at its least and its most, kg/s.
    pub burns: [f64; 2],
    /// The cab air its fan moves at those, kg/s, and the power that takes.
    pub blows: [f64; 2],
    /// See `blows`.
    pub fan: [Watts; 2],
    /// Its supply.
    pub volts: Volts,
    /// How much more air than it needs its burner gets, clean.
    pub excess: f64,
}

impl FuelHeaterSpec {
    /// A sleeper cab's 2 kW air heater on 24 V, as makers list them: 0.85 kW from 0.10 L/h to 2.2 kW from 0.28, 40 to 105 kg/h of air, 8 to 34 W.
    #[must_use]
    pub const fn cab() -> Self {
        Self {
            burns: [0.10 * 0.84 / 3_600.0, 0.28 * 0.84 / 3_600.0],
            blows: [40.0 / 3_600.0, 105.0 / 3_600.0],
            fan: [Watts::new(8.0), Watts::new(34.0)],
            volts: Volts::new(24.0),
            excess: 1.7,
        }
    }
}

/// What it is doing.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Firing {
    /// Switched off and cold.
    #[default]
    Off,
    /// Its fan clears the burner.
    Clearing,
    /// Its pin glows.
    Glowing,
    /// Its fuel ticks in and its pin still glows.
    Lighting,
    /// It burns.
    Burning,
    /// Its fan runs on.
    Cooling,
}

/// Why it has stopped by itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum HeaterFault {
    /// No flame came in three tries: it has to be reset.
    NoFlame,
    /// Its casting grew too hot.
    TooHot,
    /// Its supply sagged.
    LowVolts,
}

/// What it has round it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeaterInputs {
    /// How much is asked of it, 0 to 1; none switches it off.
    pub asks: Option<f64>,
    /// Its supply.
    pub volts: Volts,
    /// The cab's air that it takes in.
    pub cab: Kelvin,
    /// The air its burner takes in.
    pub outside: Kelvin,
    /// Whether its fuel reaches it, and the share of its warm air's way that is open.
    pub fuel: bool,
    /// See `fuel`.
    pub clear: f64,
}

/// What it gives over a step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HeaterOut {
    /// The heat its air brings the cab.
    pub heat: Watts,
    /// What it draws.
    pub draws: Watts,
    /// The fuel it has taken.
    pub fuel: Kilograms,
    /// The share of the fuel's heat that the cab gets.
    pub share: f64,
    /// The air its burner has over what the fuel needs, 1 being just enough; nothing without fuel.
    pub excess: f64,
    /// Its fan's speed, a share of the most.
    pub turns: f64,
}

/// A fuel-burning heater.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FuelHeater {
    spec: FuelHeaterSpec,
    firing: Firing,
    fault: Option<HeaterFault>,
    /// How long it has been doing it, s, how often it has tried, and how long its supply has sagged, s.
    since: f64,
    tries: u8,
    sagged: f64,
    /// The burner, the casting, K, and how far the pin glows, 0 to 1.
    burner: f64,
    casting: f64,
    pin: f64,
    /// Its soot and the raw fuel in its mesh, kg.
    soot: f64,
    wet: f64,
}

impl FuelHeater {
    /// A new one at `start`.
    #[must_use]
    pub const fn new(spec: FuelHeaterSpec, start: Kelvin) -> Self {
        let t = start.value();
        Self {
            spec,
            firing: Firing::Off,
            fault: None,
            since: 0.0,
            tries: 0,
            sagged: 0.0,
            burner: t,
            casting: t,
            pin: 0.0,
            soot: 0.0,
            wet: 0.0,
        }
    }

    /// What it is doing.
    #[must_use]
    pub const fn firing(&self) -> Firing {
        self.firing
    }

    /// Why it has stopped by itself.
    #[must_use]
    pub const fn fault(&self) -> Option<HeaterFault> {
        self.fault
    }

    /// Its burner's and its casting's temperatures.
    #[must_use]
    pub fn hot(&self) -> [Kelvin; 2] {
        [self.burner, self.casting].map(|t| Kelvin::new(t).unwrap_or(Kelvin::STANDARD_AMBIENT))
    }

    /// The soot in it.
    #[must_use]
    pub const fn soot(&self) -> Kilograms {
        Kilograms::new(self.soot)
    }

    /// Puts `soot` in it: what runs that nobody watched left.
    pub const fn soil(&mut self, soot: Kilograms) {
        self.soot = soot.value();
    }

    /// Takes its burner apart and scrapes it.
    pub const fn clean(&mut self) {
        (self.soot, self.wet) = (0.0, 0.0);
        self.reset();
    }

    /// Clears its fault.
    pub const fn reset(&mut self) {
        (self.fault, self.tries, self.sagged) = (None, 0, 0.0);
    }

    fn goes(&mut self, to: Firing) {
        (self.firing, self.since) = (to, 0.0);
    }

    /// A step.
    pub fn step(&mut self, on: &HeaterInputs, dt: Seconds) -> HeaterOut {
        let h = dt.value();
        self.since += h;
        self.minds(on, h);
        self.follows(on);
        let share = on.asks.unwrap_or(0.0).clamp(0.0, 1.0);
        let between = |[low, high]: [f64; 2], share: f64| low + (high - low) * share;
        let fuelled = matches!(self.firing, Firing::Lighting | Firing::Burning) && on.fuel;
        // It starts at three quarters and then goes to what is asked.
        let level = if self.firing == Firing::Burning { share } else { 0.75 };
        let fuel = if fuelled { between(self.spec.burns, level) } else { 0.0 };
        let turns = self.firing != Firing::Off && self.firing != Firing::Glowing;
        let blows = if turns { between(self.spec.blows, level) * on.clear.clamp(0.0, 1.0) } else { 0.0 };
        // The gas's way: soot in it takes air from the flame.
        let narrows = 1.0 / (1.0 + self.soot / CHOKES);
        let excess = self.spec.excess * narrows;
        let glows = matches!(self.firing, Firing::Glowing | Firing::Lighting);
        self.pin += (if glows { 1.0 } else { 0.0 } - self.pin) * (h / PIN.1).min(1.0);
        let made = self.burn((fuel, excess), h);
        let heat = self.gives(made, (blows, excess), on, h);
        let watts = self.spec.fan.map(Watts::value);
        let draws = if turns { between(watts, level) } else { 1.0 } + if glows { PIN.0 } else { 0.0 };
        HeaterOut {
            heat: Watts::new(heat),
            draws: Watts::new(if self.firing == Firing::Off { 0.0 } else { draws }),
            fuel: Kilograms::new(fuel * h),
            share: if fuel > 0.0 { heat / (fuel * HEAT) } else { 0.0 },
            excess: if fuel > 0.0 { excess } else { 0.0 },
            turns: if turns { between(self.spec.blows, level) / self.spec.blows[1] } else { 0.0 },
        }
    }

    /// Its own watch on its supply and its casting.
    fn minds(&mut self, on: &HeaterInputs, h: f64) {
        if self.firing == Firing::Off {
            return;
        }
        let (least, long) = SAGS;
        self.sagged = if on.volts.value() < least * self.spec.volts.value() { self.sagged + h } else { 0.0 };
        let stops = if self.sagged > long {
            Some(HeaterFault::LowVolts)
        } else if self.casting > HOTTEST {
            Some(HeaterFault::TooHot)
        } else {
            None
        };
        if stops.is_some() && self.fault.is_none() {
            self.fault = stops;
            self.goes(Firing::Cooling);
        }
        // With no supply nothing in it runs, its fan after the flame no more than its pump.
        if on.volts.value() < DEAD * self.spec.volts.value() {
            self.fault = self.fault.or(Some(HeaterFault::LowVolts));
            self.goes(Firing::Off);
        }
    }

    /// Its clock and its flame.
    fn follows(&mut self, on: &HeaterInputs) {
        let wanted = on.asks.is_some() && self.fault.is_none();
        let [clears, pins, waits, cools] = CLOCK;
        match self.firing {
            Firing::Off if wanted => self.goes(Firing::Clearing),
            Firing::Clearing | Firing::Glowing | Firing::Lighting | Firing::Burning if !wanted => {
                self.goes(Firing::Cooling);
            }
            Firing::Clearing if self.since > clears => self.goes(Firing::Glowing),
            Firing::Glowing if self.since > pins => self.goes(Firing::Lighting),
            Firing::Lighting if self.burner > STAYS + 60.0 => {
                self.tries = 0;
                self.goes(Firing::Burning);
            }
            Firing::Lighting if self.since > waits => self.fails(),
            // Its flame has gone out.
            Firing::Burning if self.burner < STAYS => self.fails(),
            Firing::Cooling if self.since > cools => self.goes(Firing::Off),
            _ => {}
        }
    }

    fn fails(&mut self) {
        self.tries += 1;
        if self.tries >= TRIES {
            self.fault = Some(HeaterFault::NoFlame);
            self.goes(Firing::Cooling);
        } else {
            self.goes(Firing::Clearing);
        }
    }

    /// Burns what it can of `fuel`, kg/s, with `excess` of the air that needs: the heat that makes, W.
    fn burn(&mut self, (fuel, excess): (f64, f64), h: f64) -> f64 {
        self.wet += fuel * h;
        // The mesh lets its fuel off as it is warm, or beside the pin.
        let lit = self.burner > STAYS || self.pin > 0.9;
        let warm = ((self.burner - 260.0) / 160.0).clamp(0.3 * self.pin, 1.0);
        let off = if lit { self.wet * (h * 0.6 * warm).min(1.0) } else { 0.0 };
        self.wet -= off;
        // Short of air only a part of it burns.
        let burns = off * excess.clamp(0.0, 1.0);
        let cold = 1.0 - ((self.burner - STAYS) / (CLEANS - STAYS)).clamp(0.0, 1.0);
        let starved = ((1.35 - excess) / 0.45).clamp(0.0, 1.0);
        let (hot, bad) = SOOTS;
        self.soot += off * (hot + (bad - hot) * kn_math::det::max(cold * cold, starved));
        let cleans = ((self.burner - CLEANS) / 150.0).clamp(0.0, 1.0);
        self.soot *= 1.0 - (OFF * cleans * h).min(1.0);
        burns * HEAT / h.max(1e-12)
    }

    /// The flame's heat into the burner, the casting and the cab's air; what the cab gets, W.
    fn gives(&mut self, made: f64, (blows, excess): (f64, f64), on: &HeaterInputs, h: f64) -> f64 {
        let (keeps, passes) = KEEPS;
        let (small, large) = HOLDS;
        // The gas carries what its fuel and its air leave it; the casting takes most of that, and less through soot.
        let gas = made / HEAT * (1.0 + AIR * excess.max(1.0)) * 1_150.0;
        let own = keeps * made;
        let hot = self.casting + if gas > 0.0 { (made - own) / gas } else { 0.0 };
        let takes = 0.77 / (1.0 + 0.35 * self.soot / CHOKES);
        let into = (gas * (hot - self.casting) * takes).max(0.0);
        let across = passes * (self.burner - self.casting);
        self.burner += (own - across) * h / small;
        // Its fan's air over the fins.
        let carries = blows * 1_006.0;
        let effect = if carries > 0.0 {
            1.0 - kn_math::det::exp(-24.0 / carries * kn_math::det::sqrt(carries / 29.0))
        } else {
            0.0
        };
        let heat = carries * effect * (self.casting - on.cab.value());
        // What stands still loses a little to the day.
        let lost = 0.35 * (self.casting - on.outside.value());
        self.casting += (into + across - heat - lost) * h / large;
        heat
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: Seconds = Seconds::new(0.1);

    fn on(asks: Option<f64>) -> HeaterInputs {
        let cold = Kelvin::from_celsius(-10.0).unwrap();
        HeaterInputs { asks, volts: Volts::new(25.0), cab: cold, outside: cold, fuel: true, clear: 1.0 }
    }

    fn runs(h: &mut FuelHeater, inputs: &HeaterInputs, seconds: u32) -> HeaterOut {
        (0..10 * seconds).fold(HeaterOut::default(), |_, _| h.step(inputs, DT))
    }

    fn new() -> FuelHeater {
        FuelHeater::new(FuelHeaterSpec::cab(), Kelvin::from_celsius(-10.0).unwrap())
    }

    /// Its maker's figures: a flame within three minutes on a hundred watts or so, then 2.2 kW for 0.28 L/h and 0.85 kW for 0.10, four fifths of the fuel's heat.
    #[test]
    fn it_gives_what_its_maker_lists() {
        let mut h = new();
        let (mut lit, mut most) = (0, 0.0_f64);
        while h.firing() != Firing::Burning && lit < 6_000 {
            most = most.max(h.step(&on(Some(1.0)), DT).draws.value());
            lit += 1;
        }
        let full = runs(&mut h, &on(Some(1.0)), 1_200);
        let hot = h.hot();
        let low = runs(&mut h, &on(Some(0.0)), 1_800);
        println!(
            "lit after {lit} tenths on {most:.0} W; {full:?} {hot:?}; {low:?} {:?}, {:.2} g",
            h.hot(),
            1e3 * h.soot().value()
        );
        assert!((600..1_800).contains(&lit) && (80.0..150.0).contains(&most));
        assert!((full.heat.value() / 2_200.0 - 1.0).abs() < 0.05 && (low.heat.value() / 850.0 - 1.0).abs() < 0.10);
        assert!(h.firing() == Firing::Burning && h.fault().is_none());
    }

    /// Ten minutes a day leave more soot each time than they burn off, and after some hundreds to a thousand of them it no longer lights; an hour flat out takes what a week of them left.
    #[test]
    fn short_runs_choke_it_and_a_long_one_cleans_it() {
        let mut h = new();
        runs(&mut h, &on(Some(0.3)), 480);
        runs(&mut h, &on(None), 900);
        let each = h.soot().value();
        h.soil(Kilograms::new(7.0 * each));
        runs(&mut h, &on(Some(1.0)), 3_900);
        let after = h.soot().value();
        println!("{:.3} g a short run; {:.3} g after an hour from {:.3}", 1e3 * each, 1e3 * after, 7e3 * each);
        assert!(each > 0.0 && after < 0.6 * 7.0 * each);
        let holds = |n: f64| {
            let mut h = new();
            h.soil(Kilograms::new(n * each));
            runs(&mut h, &on(Some(0.3)), 900);
            h.fault().is_none() && h.firing() == Firing::Burning
        };
        let fails = (1..60).map(|k| 50.0 * f64::from(k)).find(|n| !holds(*n)).unwrap();
        println!("it no longer lights after {fails} of them");
        assert!((150.0..1_500.0).contains(&fails));
    }

    /// With its warm air blocked it stops itself before its casting is at 250 °C; on a battery at 20 V it gives up; and dry it tries three times.
    #[test]
    fn it_minds_itself() {
        let mut h = new();
        runs(&mut h, &on(Some(1.0)), 600);
        runs(&mut h, &HeaterInputs { clear: 0.03, ..on(Some(1.0)) }, 900);
        println!("{:?} {:?}", h.fault(), h.hot());
        assert_eq!(h.fault(), Some(HeaterFault::TooHot));
        let mut h = new();
        runs(&mut h, &HeaterInputs { volts: Volts::new(20.0), ..on(Some(1.0)) }, 60);
        assert_eq!(h.fault(), Some(HeaterFault::LowVolts));
        // Its supply gone, not even the fan that cools its burner runs on.
        let mut h = new();
        runs(&mut h, &on(Some(1.0)), 600);
        let gone = h.step(&HeaterInputs { volts: Volts::ZERO, ..on(None) }, DT);
        assert!(gone.draws.value() == 0.0 && gone.turns == 0.0 && gone.fuel.value() == 0.0, "{gone:?}");
        let mut h = new();
        let dry = HeaterInputs { fuel: false, ..on(Some(1.0)) };
        runs(&mut h, &dry, 300);
        assert!(h.fault().is_none());
        runs(&mut h, &dry, 300);
        assert_eq!(h.fault(), Some(HeaterFault::NoFlame));
    }
}
