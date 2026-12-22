//! The air over the fuel in a tank (`machines-storage.md` §5.1): how it breathes, and the water its breath leaves.
//!
//! - **Breathing.** The tank's cap has two valves: one lets air in as fuel is drawn, at a small vacuum ([`IN`]), the other
//!   lets it out as the sun warms it, at a small pressure ([`OUT`]). Between them the air is shut in and follows
//!   `p V = n R T`. With the cap blocked, what the engine draws leaves a vacuum over the rest, and the lift pump has that to
//!   draw against. Rolled over, a ball shuts the cap so that no fuel runs out; upright it drops clear.
//! - **Water.** Each breath in brings the outside air's vapour; a cold night condenses it on the walls and it runs under the
//!   fuel (`kn_net_fluid::Moisture`). It is little, some grams in a season and less the fuller the tank; rain past a bad cap and
//!   bad fuel bring more ([`TankAir::wet`]). It lies at the lowest place, where the pick-up finds it.
//!
//! The fuel's own vapour is left out: diesel has next to none. A petrol tank's needs its own law.

use kn_math::{DVec3, det};
use kn_net_fluid::{Moisture, mixing_ratio, saturation};
use kn_storage::tank::{Tank, level};
use kn_units::{CubicMeters, Kelvin, Kilograms, Pascals, Seconds};

/// The vacuum at which its cap lets air in and the pressure at which it lets it out, Pa (estimates: of the order caps are
/// marked with, 0.03 bar and 0.1 bar).
const IN: f64 = 3e3;
const OUT: f64 = 10e3;
/// How fast its valves bring it to where they shut, 1/s (estimate).
const BREATHES: f64 = 5.0;
/// Air's gas constant, J/(kg·K), and water's density, kg/m³.
const R: f64 = 287.05;
const WATER: f64 = 1_000.0;
/// How far over it may lean before the ball shuts its cap: the cosine of 60° (estimate).
const ROLLED: f64 = 0.5;

/// The air outside.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Outside {
    /// Its pressure.
    pub pressure: Pascals,
    /// Its temperature.
    pub temperature: Kelvin,
    /// Its relative humidity, 0 to 1.
    pub humidity: f64,
}

impl Outside {
    /// The kilograms of vapour each kilogram of it carries.
    fn ratio(&self) -> f64 {
        let vapour = Pascals::new(self.humidity.clamp(0.0, 1.0) * saturation(self.temperature).value());
        mixing_ratio(vapour, self.pressure)
    }
}

/// The air and the water in a fuel tank.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TankAir {
    /// Whether dirt has blocked its cap's valves.
    pub blocked: bool,
    /// The air, kg.
    air: f64,
    moisture: Moisture,
    /// The water under the fuel, m³.
    water: f64,
    /// Its pressure over the air outside, Pa.
    gauge: f64,
}

impl TankAir {
    /// The air over what `tank` holds, as it is outside, and no water.
    #[must_use]
    pub fn new(tank: &Tank, outside: &Outside) -> Self {
        let air = outside.pressure.value() * space(tank) / (R * outside.temperature.value());
        Self {
            blocked: false,
            air,
            moisture: Moisture::new(Kilograms::new(air), outside.ratio()),
            water: 0.0,
            gauge: 0.0,
        }
    }

    /// Its pressure over the air outside: below nothing is a vacuum.
    #[must_use]
    pub const fn gauge(&self) -> Pascals {
        Pascals::new(self.gauge)
    }

    /// The water under the fuel.
    #[must_use]
    pub const fn water(&self) -> CubicMeters {
        CubicMeters::new(self.water)
    }

    /// Puts `water` in it: rain past a bad cap, or bad fuel.
    pub fn wet(&mut self, water: CubicMeters) {
        self.water += water.value().max(0.0);
    }

    /// Takes up to `water` out of it: what the pick-up drew, or its drain let go.
    pub fn take(&mut self, water: CubicMeters) {
        self.water = (self.water - water.value().max(0.0)).max(0.0);
    }

    /// Opens its cap for good or for a moment: its pressure goes to the air's.
    pub fn open(&mut self, tank: &Tank, outside: &Outside) {
        self.exchange(outside.pressure.value() * space(tank) / (R * outside.temperature.value()), outside, outside);
        self.gauge = 0.0;
    }

    /// Whether `tank`'s pick-up stands in the water: deeper there than the pick-up's mouth.
    #[must_use]
    pub fn drawn(&self, tank: &Tank) -> bool {
        let (normal, _) = tank.surface();
        let spec = tank.spec();
        self.water > 0.0 && level(normal, self.water, spec.size) > normal.dot(spec.pickup)
    }

    /// One step of `dt` over what `tank` holds, the air in it at `inside`.
    pub fn step(&mut self, tank: &Tank, outside: &Outside, inside: Kelvin, dt: Seconds) {
        let (room, t) = (space(tank), inside.value().max(1.0));
        let p = self.air * R * t / room;
        let out = outside.pressure.value();
        let shut = self.blocked || tank.surface().0.y < ROLLED;
        let to = if shut { p } else { p.clamp(out - IN, out + OUT) };
        let next = to + (p - to) * det::exp(-BREATHES * dt.value());
        let within = Outside { pressure: Pascals::new(next), temperature: inside, humidity: 0.0 };
        self.exchange(next * room / (R * t), outside, &within);
        self.gauge = next - out;
    }

    /// Brings its air to `air` kilograms, taken from `outside` or let out to it, at `within`; what condenses runs down.
    fn exchange(&mut self, air: f64, outside: &Outside, within: &Outside) {
        let entered = (air - self.air).max(0.0);
        let left = (self.air - air).max(0.0);
        self.moisture.step(
            (Kilograms::new(entered), outside.ratio()),
            (Kilograms::new(left), Kilograms::new(air)),
            within.pressure,
            within.temperature,
        );
        self.air = air;
        // What the walls shed lies under the fuel, out of the air's reach.
        self.water += self.moisture.drain().value() / WATER;
    }
}

/// The room over what `tank` holds, m³, never quite none.
fn space(tank: &Tank) -> f64 {
    let DVec3 { x, y, z } = tank.spec().size;
    let whole = x * y * z;
    (whole - tank.liquid().value()).max(1e-3 * whole)
}

#[cfg(test)]
mod tests;
