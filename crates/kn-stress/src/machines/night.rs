//! Bench 4's cab on a winter night (`docs/decisions.md` §1033): a driver asleep at −15 °C behind a standing engine, a 2 kW heater that burns the truck's own diesel, and the two batteries that have to start it in the morning.
//!
//! - **The heater** is [`FuelHeater`], on a thermostat. It lights in two minutes, and from then on takes a tenth of a litre an hour or two and less current than a lamp.
//! - **What stops it:** soot from a season of short runs, a coat over its outlet, an empty tank, or batteries that sag under its pin.
//! - **Without it** the cab is at the day's temperature within the hour, and what they breathe out freezes on the glass.

use kn_couple_machines::{Firing, FuelHeater, FuelHeaterSpec, HeaterFault, HeaterInputs, HeaterOut};
use kn_couple_weather::{Cab, CabSpec, Controls, Day, Within};
use kn_math::{DQuat, DVec3};
use kn_storage::pack::Pack;
use kn_units::{Amps, Kelvin, Seconds, Volts, WattsPerSquareMeter};
use kn_weather_radiation::Irradiance;
use kn_weather_radiation::moist::vapour;

use super::specs::starting_battery;

/// The night's air, °C, its wind, m/s, and what its clear sky gives, W/m².
const NIGHT: (f64, f64, f64) = (-15.0, 2.0, 195.0);
/// The heater's and the battery's step, s, and the cab's.
const STEP: f64 = 0.1;
const EVERY: f64 = 1.0;
/// What else the truck draws at night, W: its fridge, its telephone and its tachograph.
const DRAWS: f64 = 25.0;
/// Over how many kelvin its thermostat turns the heater down, and how far over its setting it switches it off and under it on again, K.
const TURNS: f64 = 4.0;
const SWITCHES: (f64, f64) = (2.0, 1.0);
/// A coat over its outlet leaves this much of it.
const COAT: f64 = 0.03;
/// The charge of a tired pair of batteries.
const TIRED: f64 = 0.12;

/// What the bench shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NightReading {
    /// Time, s.
    pub time: f64,
    /// What it is like in the cab.
    pub within: Within,
    /// What its heater does and why it has stopped by itself.
    pub firing: (Firing, Option<HeaterFault>),
    /// What that gave last.
    pub gives: HeaterOut,
    /// Its burner's and its casting's temperatures, °C, and its soot, g.
    pub hot: [f64; 2],
    /// See `hot`.
    pub soot: f64,
    /// The fuel it has burnt, L.
    pub burnt: f64,
    /// The batteries' voltage and charge, 0 to 1.
    pub battery: (f64, f64),
    /// Whether the acid in them has frozen, which a flat battery's does by −10 °C: they carry nothing.
    pub frozen: bool,
}

/// The cab.
pub struct NightCab {
    cab: Cab,
    day: Day,
    heater: FuelHeater,
    battery: Pack,
    volts: f64,
    amps: f64,
    /// What its thermostat is set to, °C; whether it is switched on, and whether the thermostat calls.
    pub set: f64,
    /// See `set`.
    pub on: bool,
    calls: bool,
    /// Whether a coat lies over its outlet, and whether its tank is dry.
    pub coat: bool,
    /// See `coat`.
    pub dry: bool,
    out: HeaterOut,
    burnt: f64,
    time: f64,
    since: f64,
    left: f64,
}

impl NightCab {
    /// It as the engine is stopped, at 20 °C, its heater off. `None` if its battery cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let (celsius, wind, sky) = NIGHT;
        let air = Kelvin::from_celsius(celsius)?;
        let warm = Kelvin::from_celsius(20.0)?;
        let none = WattsPerSquareMeter::new(0.0);
        let day = Day {
            sun: (DVec3::NEG_Y, -1.0),
            sunlight: (Irradiance { global: none, direct: none, diffuse: none }, none),
            longwave: WattsPerSquareMeter::new(sky),
            air: (air, DVec3::X * wind),
            vapour: vapour(air, 0.8),
            ground: (air, 0.6),
        };
        let mut cab = Cab::new(CabSpec::PICKUP, warm);
        cab.adjust(Controls { people: 1, ..Controls::default() });
        Some(Self {
            cab,
            day,
            heater: FuelHeater::new(FuelHeaterSpec::cab(), air),
            battery: starting_battery(celsius)?,
            volts: 25.0,
            amps: 0.0,
            set: 18.0,
            on: false,
            calls: true,
            coat: false,
            dry: false,
            out: HeaterOut::default(),
            burnt: 0.0,
            time: 0.0,
            since: 0.0,
            left: 0.0,
        })
    }

    /// Runs the batteries down to a tenth or so of their charge.
    pub fn tire(&mut self) {
        let spec = self.battery.spec().clone();
        for cell in self.battery.cells_mut() {
            cell.set_state_of_charge(&spec, TIRED);
        }
    }

    /// `count` runs of eight minutes a day go by, none of them watched, each from cold.
    pub fn short_runs(&mut self, count: u32) {
        let outside = self.day.air.0;
        let mut once = FuelHeater::new(FuelHeaterSpec::cab(), outside);
        let on = |asks| HeaterInputs { asks, volts: Volts::new(25.0), cab: outside, outside, fuel: true, clear: 1.0 };
        (0..13_800).for_each(|k| {
            let _ = once.step(&on(if k < 4_800 { Some(0.3) } else { None }), Seconds::new(STEP));
        });
        self.heater.soil(self.heater.soot() + once.soot() * f64::from(count));
    }

    /// Scrapes its burner, fills its tank, takes the coat off its outlet and clears its fault.
    pub const fn mend(&mut self) {
        self.heater.clean();
        (self.coat, self.dry) = (false, false);
    }

    /// Goes on by `dt`.
    pub fn step(&mut self, dt: Seconds) {
        self.left += dt.value();
        while self.left >= STEP {
            self.left -= STEP;
            self.tick();
        }
    }

    fn tick(&mut self) {
        let h = Seconds::new(STEP);
        let within = self.cab.within();
        let over = within.air.to_celsius() - self.set;
        let (stops, starts) = SWITCHES;
        self.calls = if self.calls { over < stops } else { over < -starts };
        let inputs = HeaterInputs {
            asks: (self.on && self.calls).then(|| (-over / TURNS).clamp(0.0, 1.0)),
            volts: Volts::new(self.volts),
            cab: within.air,
            outside: self.day.air.0,
            fuel: !self.dry,
            clear: if self.coat { COAT } else { 1.0 },
        };
        self.out = self.heater.step(&inputs, h);
        self.burnt += self.out.fuel.value() / 0.84;
        self.amps = (DRAWS + self.out.draws.value()) / self.volts.max(10.0);
        self.volts = 2.0 * self.battery.advance(Amps::new(self.amps), h).value();
        self.cab.heat(self.out.heat);
        self.since += STEP;
        if self.since >= EVERY {
            self.cab.stand(&self.day, (DQuat::IDENTITY, DVec3::ZERO), Seconds::new(self.since));
            self.since = 0.0;
        }
        self.time += STEP;
    }

    /// The last reading.
    #[must_use]
    pub fn reading(&self) -> NightReading {
        NightReading {
            time: self.time,
            within: self.cab.within(),
            firing: (self.heater.firing(), self.heater.fault()),
            gives: self.out,
            hot: self.heater.hot().map(Kelvin::to_celsius),
            soot: 1e3 * self.heater.soot().value(),
            burnt: self.burnt,
            battery: (self.volts, self.battery.cells().first().map_or(0.0, kn_storage::cell::Cell::state_of_charge)),
            frozen: self.battery.cells().iter().any(kn_storage::cell::Cell::frozen),
        }
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        self.step(Seconds::new(seconds));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Eight hours at −15 °C: the heater keeps the cab at what it is set to on two litres or less and a tenth or so of its batteries; without it the cab is under freezing within the hour and there is frost on its glass.
    #[test]
    fn a_heater_brings_its_driver_through_the_night() {
        let mut with = NightCab::new().unwrap();
        with.on = true;
        with.run(8.0 * 3_600.0);
        let r = with.reading();
        println!("{r:.3?}");
        assert!((r.within.air.to_celsius() - with.set).abs() < 3.5 && r.firing.1.is_none());
        assert!((0.5..2.4).contains(&r.burnt) && r.battery.1 > 0.70);
        let mut without = NightCab::new().unwrap();
        without.run(3_600.0);
        let hour = without.reading();
        println!("{hour:.3?}");
        assert!(hour.within.air.to_celsius() < 0.0 && hour.within.mist.0.value() > 1e-3);
    }

    /// A thousand and a half short runs and it lights no more; flat batteries sag under its pin; a coat over its outlet and it stops itself.
    #[test]
    fn it_stops_for_soot_a_flat_battery_and_a_coat() {
        let faults = |spoil: fn(&mut NightCab)| {
            let mut c = NightCab::new().unwrap();
            c.on = true;
            spoil(&mut c);
            c.run(1_500.0);
            println!("{:.3?}", c.reading());
            c.reading().firing.1
        };
        assert_eq!(faults(|_| {}), None);
        assert_eq!(faults(|c| c.short_runs(1_500)), Some(HeaterFault::NoFlame));
        assert_eq!(faults(NightCab::tire), Some(HeaterFault::LowVolts));
        assert_eq!(faults(|c| c.coat = true), Some(HeaterFault::TooHot));
    }
}
