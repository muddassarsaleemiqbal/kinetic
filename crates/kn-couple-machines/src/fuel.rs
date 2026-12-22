//! An engine's fuel system as a placed circuit in the network solver (`machines-engines.md` §3.1): a lift pump draws from
//! the tank's pick-up through its strainer and drives the fuel through a filter to the injection pump, which fills the rail
//! the injectors draw on; what the engine does not burn bleeds back to the tank. What it can give is the engine's
//! `kn_engine::engine::Inputs::fuel_supply`, so a blocked strainer, a clogged or waxed filter, a dead lift pump, a holed
//! line or a pick-up out of the fuel takes the engine's power by how far it holds the fuel back.
//!
//! - **Rail:** `dp/dt = (β/V)(Q_pump − Q_injected)` (§3.1). The injection pump delivers no more than its stroke and what
//!   reaches it; the injectors open at [`OPENS`] and deliver as the root of the rail's pressure over its setting. A start
//!   therefore waits until cranking has filled the rail. A petrol engine has none: its injectors sit on the lift pump's own
//!   pressure.
//! - **Air:** a pick-up out of the fuel draws air, which reaches the filter after the line's volume and mixes with what
//!   is in it. Gas in the injection pump is squeezed, not moved: past [`LOCKED`] it moves nothing, and the engine stops
//!   some time after the tank ran dry. Fuel in the tank does not start it again until the air has been driven out through
//!   the bleed, by an electric lift pump with the key on or a hand on the primer.
//! - **Water:** what the pick-up draws of it stays in the filter's bowl until that is full (the driver has a light for it), and
//!   then goes on to the injectors, which have so much less to burn and are eaten by it. Below freezing the bowl's water shuts
//!   the filter as it fills it.
//! - **The tank's air:** a vacuum over the fuel is so much less for the lift pump to give (`crate::TankAir`).
//! - **Cold:** diesel below its filter-plugging point leaves its wax in the filter (EN 116).
//!
//! The spec's numbers are estimates (`docs/decisions.md` §609).

use kn_math::det;
use kn_net_core::{Domain, Handle, Network, Node};
use kn_net_fluid::{Fluid, Impeller, Leak, Orifice, Reservoir, Volume};
use kn_units::{
    CubicMeters, CubicMetersPerSecond, Kelvin, KilogramsPerSecond, Meters, Pascals, RadiansPerSecond, Seconds,
    SquareMeters,
};

/// The rail pressure a diesel's injectors open at, Pa.
const OPENS: f64 = 2.0e7;
/// The least pressure that fills the injection pump, Pa gauge (estimate).
const FILLS: f64 = 0.15e5;
/// The share of gas that stops the injection pump moving any fuel (estimate).
const LOCKED: f64 = 0.10;
/// How far below its plugging point the wax shuts the filter, K, and what it leaves open (estimates).
const WAX: (f64, f64) = (6.0, 0.02);
/// The share of its filter's housing that the bowl under it is (estimate).
const BOWL: f64 = 0.3;
/// Water's freezing point, K.
const FREEZES: f64 = 273.15;
/// The share of its lift pump's pressure that a petrol engine's injectors are sized at, by its regulator (estimate).
const SETTING: f64 = 0.7;
/// How much more than the most it burns an engine's injection pump can move at its rated speed.
const SPARE: f64 = 2.0;

/// How an engine's fuel system is built.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FuelSpec {
    /// The most the engine burns.
    pub most: CubicMetersPerSecond,
    /// The lift pump's shut-off pressure and its free delivery.
    pub lift: (Pascals, CubicMetersPerSecond),
    /// True when a motor turns it with the key on; false when the crank does, in proportion to its speed.
    pub electric: bool,
    /// The engine's rated crank speed, which the lift pump on a crank and the injection pump are sized at.
    pub rated: RadiansPerSecond,
    /// The line from the tank: its length and bore.
    pub line: (Meters, Meters),
    /// The strainer in the pick-up, as one opening.
    pub strainer: SquareMeters,
    /// The clean filter's drop at the most the engine burns, and its housing's volume.
    pub filter: (Pascals, CubicMeters),
    /// The bleed back to the tank, as one opening.
    pub bleed: SquareMeters,
    /// The rail's set pressure and volume; none on a petrol engine's port injection, whose setting is the lift pump's.
    pub rail: Option<(Pascals, CubicMeters)>,
    /// The temperature the fuel's wax starts to plug the filter at (EN 116), of diesel.
    pub plugs: Option<Kelvin>,
}

impl FuelSpec {
    /// A common-rail diesel's that burns `most` of fuel at `rated`: a 0.6 bar diaphragm lift pump, a 1,200 bar rail, summer diesel
    /// (−5 °C) or winter's (−20 °C).
    #[must_use]
    pub fn diesel(
        most: KilogramsPerSecond,
        rated: RadiansPerSecond,
        fluid: Fluid,
        electric: bool,
        winter: bool,
    ) -> Self {
        let q = most.value() / fluid.density.value();
        let area =
            |over: f64, drop: f64| SquareMeters::new(over * q / (0.6 * det::sqrt(2.0 * drop / fluid.density.value())));
        Self {
            most: CubicMetersPerSecond::new(q),
            lift: (Pascals::new(0.6e5), CubicMetersPerSecond::new(6.0 * q)),
            electric,
            rated,
            line: (Meters::new(3.0), Meters::new(0.006 * det::sqrt(q / 6e-6))),
            strainer: area(4.0, 0.02e5),
            filter: (Pascals::new(0.02e5), CubicMeters::new(0.5e-3 * q / 6e-6)),
            bleed: area(1.5, 0.45e5),
            rail: Some((Pascals::new(1.2e8), CubicMeters::new(25e-6 * q / 6e-6))),
            plugs: Kelvin::from_celsius(if winter { -20.0 } else { -5.0 }),
        }
    }

    /// A port-injected petrol engine's, with its 4 bar pump in the tank.
    #[must_use]
    pub fn petrol(most: KilogramsPerSecond, rated: RadiansPerSecond, fluid: Fluid) -> Self {
        let base = Self::diesel(most, rated, fluid, true, false);
        let q = base.most.value();
        Self {
            lift: (Pascals::new(4.0e5), CubicMetersPerSecond::new(5.0 * q)),
            filter: (Pascals::new(0.05e5), CubicMeters::new(0.1e-3 * q / 6e-6)),
            bleed: SquareMeters::new(base.bleed.value() * 0.35),
            rail: None,
            plugs: None,
            ..base
        }
    }
}

/// What can go wrong with it from outside.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FuelFaults {
    /// The share of the strainer that rags or scale block.
    pub blocked: f64,
    /// The share of the filter's media that dirt has clogged.
    pub clogged: f64,
    /// False with a dead lift pump.
    pub lift: bool,
    /// A hole in the line after the lift pump: one as wide as the line is a line cut through, past which nothing goes.
    pub hole: SquareMeters,
}

impl Default for FuelFaults {
    fn default() -> Self {
        Self { blocked: 0.0, clogged: 0.0, lift: true, hole: SquareMeters::ZERO }
    }
}

/// What works on a fuel system over a step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FuelInputs {
    /// The crank's speed, rad/s.
    pub omega: f64,
    /// What the engine asks for (`kn_engine::engine::Outputs::fuel_asked`), kg/s.
    pub asked: f64,
    /// True with the key on.
    pub key: bool,
    /// How hard a hand works the primer, 0 to 1.
    pub primer: f64,
    /// True while the tank's pick-up draws air (`kn_storage::tank::Tank::starved`), or the tank is empty.
    pub starved: bool,
    /// True while it draws the water under the fuel (`crate::TankAir::drawn`).
    pub water: bool,
    /// The pressure of the air over the fuel, gauge.
    pub tank: Pascals,
    /// The fuel's temperature.
    pub fuel: Kelvin,
}

/// An engine's fuel system laid in a network.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FuelSystem {
    /// How it is built.
    pub spec: FuelSpec,
    /// What is wrong with it.
    pub faults: FuelFaults,
    fluid: Fluid,
    tank: Handle<Reservoir>,
    strainer: Handle<Orifice>,
    pump: Handle<Impeller>,
    hole: Handle<Orifice>,
    filter: Handle<Leak>,
    bleed: Handle<Orifice>,
    injection: Handle<Leak>,
    fine: Node,
    /// The rail's pressure, Pa.
    rail: f64,
    /// The share of gas in the line and in the filter.
    air: [f64; 2],
    /// The share of water in the line and in what leaves the filter, what lies in the filter's bowl, m³, and what the last step drew
    /// from the tank.
    water: [f64; 2],
    bowl: f64,
    wet: f64,
}

impl FuelSystem {
    /// The system of `spec` laid in `net`, full of `fluid`, its rail without pressure.
    pub fn lay(net: &mut Network<f64>, spec: &FuelSpec, fluid: Fluid) -> Self {
        let (suction, feed, fine) = (net.node(Domain::Fuel), net.node(Domain::Fuel), net.node(Domain::Fuel));
        let mouth = net.node(Domain::Fuel);
        let tank = net.add(Reservoir::new(mouth));
        let strainer = net.add(Orifice::new(mouth, suction, spec.strainer, fluid));
        let (head, free) = spec.lift;
        let pump =
            net.add(Impeller::stroked((suction, feed), head, free, RadiansPerSecond::new(1.0), spec.line, fluid));
        let hole = net.add(Orifice::new(feed, Node::REFERENCE, SquareMeters::ZERO, fluid));
        let filter = net.add(Leak::new(feed, fine, spec.most, spec.filter.0));
        let bleed = net.add(Orifice::new(fine, mouth, spec.bleed, fluid));
        let most = CubicMetersPerSecond::new(SPARE * spec.most.value());
        let injection = net.add(Leak::new(fine, Node::REFERENCE, most, Pascals::new(FILLS)));
        for (node, volume) in [(feed, 0.2), (fine, 1.0)] {
            net.add(Volume::new(node, CubicMeters::new(volume * spec.filter.1.value()), fluid));
        }
        let faults = FuelFaults::default();
        Self {
            spec: *spec,
            faults,
            fluid,
            tank,
            strainer,
            pump,
            hole,
            filter,
            bleed,
            injection,
            fine,
            rail: 0.0,
            air: [0.0; 2],
            water: [0.0; 2],
            bowl: 0.0,
            wet: 0.0,
        }
    }

    /// Sets the system going for a step of `dt` with `i` working on it, from where the last step of `net` left it: the fuel
    /// it took out of the tank over that last step.
    pub fn drive(&mut self, net: &mut Network<f64>, i: &FuelInputs, dt: Seconds) -> CubicMeters {
        let (dt, f) = (dt.value(), self.faults);
        let drawn = net.get(self.pump).map_or(0.0, |p| p.flow().value()).max(0.0);
        let passed = net.get(self.filter).map_or(0.0, |p| p.flow().value()).max(0.0);
        let back = net.get(self.bleed).map_or(0.0, |p| p.flow().value());
        let arrived = net.get(self.injection).map_or(0.0, |p| p.flow().value());
        // The gas moves with the fuel through two mixed volumes, the line and the filter.
        let (bore, length) = (self.spec.line.1.value(), self.spec.line.0.value());
        let line = 0.25 * core::f64::consts::PI * bore * bore * length;
        let mixes = |held: f64, comes: f64, q: f64, v: f64| held + (comes - held) * q * dt / (v + q * dt);
        let [before, _] = self.air;
        self.air[0] = mixes(before, if i.starved { 1.0 } else { 0.0 }, drawn, line);
        self.air[1] = mixes(self.air[1], self.air[0], passed, self.spec.filter.1.value());
        self.settle_water(i, (drawn, passed), line, dt);
        let wants = self.inject(i, arrived, dt);
        if let Some(tank) = net.get_mut(self.tank) {
            tank.set_pressure(i.tank);
        }

        let turns = match (f.lift, self.spec.electric) {
            (true, true) if i.key => 1.0,
            (true, false) => (i.omega / self.spec.rated.value()).max(0.0),
            _ => 0.0,
        };
        if let Some(pump) = net.get_mut(self.pump) {
            pump.drive(RadiansPerSecond::new(turns.max(0.7 * i.primer.clamp(0.0, 1.0))), 1.0);
        }
        if let Some(strainer) = net.get_mut(self.strainer) {
            strainer.set_area(SquareMeters::new(self.spec.strainer.value() * (1.0 - f.blocked.clamp(0.0, 1.0))));
        }
        if let Some(hole) = net.get_mut(self.hole) {
            hole.set_area(f.hole);
        }
        let (falls, least) = WAX;
        let waxed = self.spec.plugs.map_or(1.0, |t| ((i.fuel.value() - t.value()) / falls + 1.0).clamp(least, 1.0));
        if let Some(filter) = net.get_mut(self.filter) {
            let iced = if i.fuel.value() < FREEZES { 1.0 - (1.0 - least) * self.bowl_filled() } else { 1.0 };
            let bore = self.spec.line.1.value();
            let past = (1.0 - f.hole.value() / (0.25 * core::f64::consts::PI * bore * bore)).clamp(1e-6, 1.0);
            filter.set_open(waxed * iced * past * (1.0 - f.clogged.clamp(0.0, 1.0)));
        }
        // It takes what it wants at any pressure that fills it, and what comes below that.
        let pressure = net.potential(self.fine).max(FILLS);
        if let Some(injection) = net.get_mut(self.injection) {
            injection.set_open(wants / (SPARE * self.spec.most.value()) * FILLS / pressure);
        }
        // The bleed gives back fuel; what it carries of gas was never the tank's.
        let fuel = if i.starved || i.water { 0.0 } else { drawn };
        CubicMeters::new((fuel - back.max(0.0) * (1.0 - self.air[1]) * (1.0 - self.water[1])) * dt)
    }

    /// Moves the water on over `dt`, `drawn` through the line of volume `line` and `passed` through the filter: it stays in the bowl
    /// until that is full.
    fn settle_water(&mut self, i: &FuelInputs, (drawn, passed): (f64, f64), line: f64, dt: f64) {
        let water = i.water && !i.starved;
        self.wet = if water { drawn * dt } else { 0.0 };
        let [held, _] = self.water;
        let now = held + (if water { 1.0 } else { 0.0 } - held) * drawn * dt / (line + drawn * dt);
        let bowl = BOWL * self.spec.filter.1.value();
        let comes = held * passed * dt;
        let stays = comes.min((bowl - self.bowl).max(0.0));
        self.bowl += stays;
        let on = if comes > 0.0 { held * (1.0 - stays / comes) } else { 0.0 };
        self.water = [now, on];
    }

    /// Fills the rail with what `arrived` over the last step and lets the injectors draw on it: what the injection pump
    /// wants next, m³/s.
    fn inject(&mut self, i: &FuelInputs, arrived: f64, dt: f64) -> f64 {
        let asked = i.asked.max(0.0) / self.fluid.density.value();
        let fill = (1.0 - self.air[1] / LOCKED).max(0.0);
        // The rail holds water as well as it does fuel, so its pressure stands and only the burning is short.
        let Some((setting, volume)) = self.spec.rail else {
            return asked * self.supply_at(0.0);
        };
        let stiff = self.fluid.bulk_modulus.value() / volume.value();
        let burnt = asked * self.supply_at(self.rail);
        self.rail = (self.rail + dt * stiff * (arrived * fill - burnt)).clamp(0.0, 1.05 * setting.value());
        // Its stroke at this speed, no more than fills the rail again.
        let stroke = SPARE * self.spec.most.value() * (i.omega / self.spec.rated.value()).clamp(0.0, 1.2);
        (burnt + (setting.value() - self.rail) / (stiff * dt.max(1e-9))).clamp(0.0, stroke)
    }

    /// The share of what the engine asks for that the injectors give with the rail at `rail`.
    fn supply_at(&self, rail: f64) -> f64 {
        match self.spec.rail {
            Some((setting, _)) if rail > OPENS => det::sqrt(rail / setting.value()).min(1.0),
            Some(_) => 0.0,
            None => 1.0,
        }
    }

    /// The share of what the engine asks for that it gets: the engine's `fuel_supply`.
    #[must_use]
    pub fn supply(&self, net: &Network<f64>) -> f64 {
        let fuel = 1.0 - self.water[1];
        if self.spec.rail.is_some() {
            return self.supply_at(self.rail) * fuel;
        }
        // Port injectors deliver as the root of the pressure over them, and only fuel burns.
        let setting = SETTING * self.spec.lift.0.value();
        det::sqrt((net.potential(self.fine) / setting).clamp(0.0, 1.0)) * (1.0 - self.air[1]) * fuel
    }

    /// How full of water the filter's bowl is, 0 to 1; at half the driver's light comes on.
    #[must_use]
    pub fn bowl_filled(&self) -> f64 {
        (self.bowl / (BOWL * self.spec.filter.1.value())).clamp(0.0, 1.0)
    }

    /// Opens the bowl's drain until fuel runs clear.
    pub const fn drain(&mut self) {
        self.bowl = 0.0;
    }

    /// The water it took out of the tank over the last step, and the share of water in what its injectors get.
    #[must_use]
    pub const fn water(&self) -> (CubicMeters, f64) {
        (CubicMeters::new(self.wet), self.water[1])
    }

    /// The feed pressure after the filter, Pa gauge, and the rail's, Pa.
    #[must_use]
    pub fn pressures(&self, net: &Network<f64>) -> [f64; 2] {
        [net.potential(self.fine), self.rail]
    }

    /// The share of gas in the line and in the filter.
    #[must_use]
    pub const fn air(&self) -> [f64; 2] {
        self.air
    }

    /// What runs out of a hole in the line, m³/s.
    #[must_use]
    pub fn spills(&self, net: &Network<f64>) -> f64 {
        net.get(self.hole).map_or(0.0, |h| h.flow().value())
    }
}

#[cfg(test)]
mod tests;
