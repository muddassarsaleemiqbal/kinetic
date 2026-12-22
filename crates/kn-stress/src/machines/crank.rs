//! Bench 5's cold-crank rig (`machines.md` §6.2; DC-06, DC-07 and ST-02 coupled): ST-02's 90 Ah, 760 CCA 12 V
//! battery in a water bath at 25 °C or −18 °C (as EN 50342-1 tests one), on an electronic load that draws a set
//! current. It cranks (SAE J537's 760 A for 30 s, then rests) or runs down at a constant rate to its cut-off, the time
//! set against Peukert's law at its own exponent, 1.25: `t = 20 h (C₂₀ / 20 / I)^1.25`, scaled by its cold capacity
//! at −18 °C. The rig takes any step, so the lab can run a 20-hour discharge in minutes.
//!
//! It also ill-uses the battery (`kn_storage::lead_acid::Condition`): a charger at an alternator's voltage or a stuck regulator's,
//! and a month at a time ([`CrankRig::month`]) on it, or left standing: flat it sulphates, overcharged it boils dry, and flat in the
//! cold bath it freezes and cracks its case.
//!
//! And it can stand in a box ([`Lid`]): what hydrogen it gives off gathers under the lid until a spark finds it.

mod housing;

pub use housing::{Housing, Lid};
use kn_storage::lead_acid::Condition;
use kn_storage::pack::Pack;
use kn_units::{Amps, Kelvin, Seconds, WattsPerKelvin};

use super::specs::starting_battery;

/// The battery's 20-hour capacity, Ah, and its Peukert exponent (ST-02's).
const AMP_HOURS: f64 = 90.0;
const PEUKERT: f64 = 1.25;
/// Its cold-cranking rating, A (ST-02's).
pub const CCA: f64 = 760.0;
/// SAE J537's crank: 30 s.
pub const CRANK_SECONDS: f64 = 30.0;
/// The bath's hold on each cell, W/K (an estimate: a stirred water bath on a cell's walls). It holds a slow
/// discharge at the bath's temperature against the cell's own reversible cooling; a crank's heat outruns it.
const BATH: f64 = 25.0;
/// The rates the rig runs down at, A: C/20, C/5, C/1 and 3C.
pub const RATES: [f64; 4] = [AMP_HOURS / 20.0, AMP_HOURS / 5.0, AMP_HOURS, 3.0 * AMP_HOURS];

/// The chargers' voltages: an alternator's, and one whose regulator has stuck.
pub const CHARGERS: [f64; 2] = [14.4, 16.0];
/// The most a charger gives, A (an estimate: a car's alternator).
const ALTERNATOR: f64 = 90.0;
/// A month, s, and the steps it is taken in, s.
const MONTH: f64 = 30.0 * 86_400.0;
const MINUTE: f64 = 60.0;

/// What the load does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Load {
    /// Nothing drawn.
    Rest,
    /// SAE J537's crank: 760 A for 30 s, then rest.
    Crank,
    /// A constant current, A, until the battery is spent.
    Draw(f64),
    /// A charger holding this voltage, V, as far as its current goes.
    Charge(f64),
}

/// What the rig shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CrankReading {
    /// Time since the load was set, s.
    pub time: f64,
    /// The battery's terminal voltage, V.
    pub volts: f64,
    /// Its current, A (discharge positive).
    pub amps: f64,
    /// Ah delivered since the load was set.
    pub delivered: f64,
    /// When it was spent, s after the load was set.
    pub spent: Option<f64>,
    /// The terminal voltage at 30 s of a crank, V.
    pub at_thirty: Option<f64>,
}

/// The rig.
pub struct CrankRig {
    battery: Pack,
    celsius: f64,
    load: Load,
    reading: CrankReading,
    housing: Housing,
}

impl CrankRig {
    /// A full battery at `celsius`, resting. `None` if it cannot be built.
    #[must_use]
    pub fn new(celsius: f64) -> Option<Self> {
        let mut battery = starting_battery(celsius)?;
        battery.thermal_mut().cooling = WattsPerKelvin::new(BATH);
        let volts = battery.volts().iter().sum();
        let reading = CrankReading { volts, ..CrankReading::default() };
        Some(Self { battery, celsius, load: Load::Rest, reading, housing: Housing::new()? })
    }

    /// Its temperature, °C.
    #[must_use]
    pub const fn celsius(&self) -> f64 {
        self.celsius
    }

    /// Sets the load, from the start of its clock.
    pub fn set_load(&mut self, load: Load) {
        self.load = load;
        self.reading = CrankReading { volts: self.reading.volts, ..CrankReading::default() };
    }

    /// The load.
    #[must_use]
    pub const fn load(&self) -> Load {
        self.load
    }

    /// The battery, to read.
    #[must_use]
    pub const fn battery(&self) -> &Pack {
        &self.battery
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> CrankReading {
        self.reading
    }

    /// Peukert's time for a constant `amps` from full at this temperature, s: its 20-hour time at the rate, scaled
    /// by its 20-hour capacity here against 25 °C's (`kn-storage`'s cold table, DC-07's).
    #[must_use]
    pub fn peukert(&self, amps: f64) -> f64 {
        let cold = self.battery.spec().wells.as_ref().map_or(1.0, |k| k.usable(self.celsius + 273.15));
        cold * 20.0 * 3600.0 * libm::pow(AMP_HOURS / 20.0 / amps, PEUKERT)
    }

    /// One step of `dt`, s.
    pub fn step(&mut self, dt: f64) {
        let spec = self.battery.spec().clone();
        // Once spent, the load lets go and stays off: rested, the bound well gives charge back (DC-06).
        let spent = self.reading.spent.is_some() || self.battery.cells().iter().any(|c| c.exhausted(&spec));
        let r = &mut self.reading;
        let amps = match self.load {
            Load::Rest => 0.0,
            Load::Crank if r.time < CRANK_SECONDS - 0.5 * dt => CCA,
            Load::Crank => 0.0,
            Load::Draw(_) if spent => 0.0,
            Load::Draw(a) => a,
            Load::Charge(volts) => {
                let line = self.battery.companion(Seconds::new(dt));
                line.map_or(0.0, |(e, r)| ((e.value() - volts) / r.value()).clamp(-ALTERNATOR, 0.0))
            }
        };
        if spent && r.spent.is_none() && matches!(self.load, Load::Draw(_)) {
            r.spent = Some(r.time);
        }
        r.volts = self.battery.advance(Amps::new(amps), Seconds::new(dt)).value();
        r.amps = amps;
        self.housing.step(&self.battery, dt);
        r.delivered += amps * dt / 3600.0;
        r.time += dt;
        if self.load == Load::Crank && r.at_thirty.is_none() && r.time >= CRANK_SECONDS - 0.5 * dt {
            r.at_thirty = Some(r.volts);
        }
    }

    /// Its cells' condition, the worst of each.
    #[must_use]
    pub fn condition(&self) -> Condition {
        let worst = |a: Condition, b: Condition| Condition {
            sulphate: a.sulphate.max(b.sulphate),
            water: a.water.min(b.water),
            cracked: a.cracked || b.cracked,
        };
        let new = Condition { sulphate: 0.0, water: 1.0, cracked: false };
        self.battery.cells().iter().fold(new, |a, c| worst(a, c.condition()))
    }

    /// Its state of charge, and whether it is frozen.
    #[must_use]
    pub fn state(&self) -> (f64, bool) {
        let cells = self.battery.cells();
        let charge = cells.iter().map(kn_storage::cell::Cell::state_of_charge).fold(1.0, f64::min);
        (charge, cells.iter().any(kn_storage::cell::Cell::frozen))
    }

    /// Moves it to a bath at `celsius`.
    pub fn bathe(&mut self, celsius: f64) {
        if let Some(t) = Kelvin::from_celsius(celsius) {
            self.celsius = celsius;
            self.battery.thermal_mut().coolant = t;
        }
    }

    /// Tops its cells up with water.
    pub fn top_up(&mut self) {
        for c in self.battery.cells_mut() {
            c.top_up();
        }
    }

    /// The box it stands in.
    #[must_use]
    pub const fn housing(&self) -> &Housing {
        &self.housing
    }

    /// Puts the box's lid on or takes it off, a burst box replaced.
    pub const fn cover(&mut self, lid: Lid) {
        self.housing.cover(lid);
    }

    /// A spark in the box, as a clamp pulled off a terminal makes: whether anything lit.
    pub fn spark(&mut self) -> bool {
        self.housing.spark(&mut self.battery)
    }

    /// A month goes by with its load as it is.
    pub fn month(&mut self) {
        self.run(MONTH, MINUTE);
    }

    /// Runs `seconds` more in steps of `dt`.
    pub fn run(&mut self, seconds: f64, dt: f64) {
        let end = self.reading.time + seconds;
        while self.reading.time < end - 0.5 * dt {
            self.step(dt);
        }
    }
}

#[cfg(test)]
mod tests;
