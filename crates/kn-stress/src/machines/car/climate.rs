//! The car's cab on a hot day: an hour in the sun at 35 °C, then its air conditioning on the engine's belt.

use kn_couple_weather::{Cab, CabSpec, Controls, Cooler, Cooling, Day, Within};
use kn_math::{DQuat, DVec3};
use kn_refrigeration::{CircuitSpec, Reading};
use kn_units::{
    CubicMetersPerSecond, Kelvin, KilogramsPerSecond, RadiansPerSecond, Seconds, SquareMeters, WattsPerSquareMeter,
};
use kn_weather_radiation::Irradiance;
use kn_weather_radiation::moist::vapour;

/// The compressor's pulley turns this many times for each turn of the crank.
const BELT: f64 = 1.25;
/// Its blower, m³/s, and what its fan draws through the condenser, kg/s, and its speed drives through, kg/s for each m/s.
const BLOWS: f64 = 0.12;
const FAN: f64 = 0.35;
const RAM: f64 = 0.02;
/// How long between two of its cab's steps, s.
const EVERY: f64 = 0.1;
/// A stone's hole in its condenser, 0.4 mm across, m².
const STONE: f64 = 1.26e-7;

/// How its cab stands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClimateReading {
    /// What it is like inside.
    pub within: Within,
    /// What its cooler does.
    pub cooler: Option<Reading>,
}

/// Its cab.
pub(super) struct Climate {
    cab: Cab,
    day: Day,
    on: bool,
    holed: bool,
    since: f64,
    torque: f64,
}

impl Climate {
    pub(super) fn new() -> Self {
        let air = Kelvin::from_celsius(35.0).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let sun = DVec3::new(0.3, 0.866, 0.4).normalize();
        let [direct, diffuse, global] = [870.0, 110.0, 850.0].map(WattsPerSquareMeter::new);
        let day = Day {
            sun: (sun, sun.y),
            sunlight: (Irradiance { global, direct, diffuse }, WattsPerSquareMeter::new(1_325.0)),
            longwave: WattsPerSquareMeter::new(400.0),
            air: (air, DVec3::X * 1.5),
            vapour: vapour(air, 0.4),
            ground: (air, 0.2),
        };
        let mut cab = Cab::new(CabSpec::PICKUP, air);
        cab.stand(&day, (DQuat::IDENTITY, DVec3::ZERO), Seconds::new(3_600.0));
        cab.fit(CircuitSpec::PICKUP, air);
        Self { cab, day, on: false, holed: false, since: 0.0, torque: 0.0 }
    }

    /// Switches its cooler on or off, its own air going round it; and says which.
    pub(super) const fn switch(&mut self) -> bool {
        self.on = !self.on;
        self.on
    }

    /// Puts a stone through its condenser, or mends it and charges it afresh; and says which.
    pub(super) fn hole(&mut self) -> bool {
        self.holed = !self.holed;
        if self.holed {
            if let Some(cooler) = self.cab.cooler_mut() {
                cooler.hole(SquareMeters::new(STONE));
            }
        } else {
            self.cab.fit(CircuitSpec::PICKUP, self.day.air.0);
        }
        self.holed
    }

    pub(super) fn reading(&self) -> ClimateReading {
        ClimateReading { within: self.cab.within(), cooler: self.cab.cooler().map(Cooler::reading) }
    }

    /// `dt` with the engine at `engine` rad/s and the car at `speed` m/s; what its belt takes from the crank, N·m.
    pub(super) fn step(&mut self, engine: f64, speed: f64, dt: f64) -> f64 {
        self.since += dt;
        if self.since >= EVERY {
            let draught = KilogramsPerSecond::new(FAN + RAM * speed.abs());
            let cooling = Cooling { speed: RadiansPerSecond::new(BELT * engine.abs()), draught };
            self.cab.adjust(Controls {
                blower: CubicMetersPerSecond::new(if self.on { BLOWS } else { 0.0 }),
                cooling: self.on.then_some(cooling),
                recirculates: true,
                people: 1,
                ..Controls::default()
            });
            self.cab.stand(&self.day, (DQuat::IDENTITY, DVec3::X * speed), Seconds::new(self.since));
            self.since = 0.0;
            self.torque = self.cab.cooler().map_or(0.0, |c| BELT * c.torque().value());
        }
        // Its pistons hold the crank back whichever way that turns, and nothing at rest.
        self.torque * engine.clamp(-1.0, 1.0)
    }
}
