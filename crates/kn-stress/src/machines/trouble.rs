//! Bench 1's third station (`machines-engines.md` §2 to §5): MECH-05's diesel with everything it lives on, each a placed
//! circuit in one network: its cooling, its oil and its fuel from a tank, with its air filter and its hours. It stands
//! against a brake, and one thing after another can be made to go wrong with it; what follows, follows from the circuits.
//!
//! Each step the circuits' last state feeds the engine (`t_coolant`, `oil_pressure`, `fuel_supply`, `filter`, `oil_age`), the
//! engine's shaft takes its torque and the brake's, and what the engine gave drives the circuits for the network's step.

use core::f64::consts::PI;

use kn_couple_machines::{
    Cooling, CoolingInputs, CoolingSpec, FuelInputs, FuelSpec, FuelSystem, LubeSpec, Lubrication, Outside, Service,
    TankAir,
};
use kn_engine::engine::{Engine, Inputs};
use kn_engine::governor::Governor;
use kn_math::DVec3;
use kn_net::fluid::{DIESEL, HYDRAULIC_OIL};
use kn_net::{Network, Settings};
use kn_storage::tank::{Tank, TankSpec};
use kn_units::{
    CubicMeters, CubicMetersPerRadian, Kelvin, Kilograms, KilogramsPerCubicMeter, KilogramsPerSecond, Meters, Pascals,
    RadiansPerSecond, Seconds, SquareMeters, SquareMetersPerSecond, Watts,
};

use super::specs::four_five;

const DT: f64 = 1.0 / 240.0;
/// Its rated speed, and where its governor is set, rad/s.
const RATED: f64 = 2_200.0 * PI / 30.0;
const SET: f64 = 1_800.0 * PI / 30.0;
/// The engine's and the brake's inertia at the crank, kg·m².
const INERTIA: f64 = 1.6;
/// The starter's stall torque, N·m, and free speed, rad/s, at the crank; it lets go at 400 rpm.
const STARTER: (f64, f64) = (700.0, 32.0);
const RELEASE: f64 = 400.0 * PI / 30.0;
/// The most the brake takes, N·m.
pub const MOST: f64 = 450.0;
/// The engine's oil: its density, kg/m³, and the thermal mass of the sump with its oil, J/K, its cooler's conductance to
/// the coolant and its skin's to the air, W/K (estimates of a 4.5 L diesel's).
const OIL: (f64, f64, [f64; 2]) = (870.0, 30e3, [450.0, 15.0]);
/// The dust in a field behind a harvester, kg/m³ (estimate).
const DUSTY: f64 = 1e-3;
/// How far below the top hose a crash holes the radiator: its middle.
const CORE: Meters = Meters::new(0.3);
/// How deep the tank is filled, m³, and how steep the bench's slope is, rad.
const FILLED: f64 = 0.030;
const SLOPE: f64 = 0.44;
/// The tank filled to its brim, m³, and what water gets into it, m³, its pick-up's mouth 4.5 L of it over the floor.
const BRIM: f64 = 0.2244;
const WATER: f64 = 5.5e-3;
/// The water that eats one injector away, m³ (estimate).
const EATS: f64 = 50e-6;

/// What can be made to go wrong.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Trouble {
    /// Nothing.
    None,
    /// The belt that turns the water pump and the fan comes off.
    Belt,
    /// Chaff covers the radiator.
    Chaff,
    /// A hose splits.
    Hose,
    /// One cylinder's injector is dead.
    Injector,
    /// One cylinder's rings are worn out.
    Rings,
    /// The oil's line is cut.
    Oil,
    /// The turbocharger's shaft is worn out.
    Turbo,
    /// The fuel filter is clogged.
    FuelFilter,
    /// The machine stands on a slope with its tank low.
    Slope,
    /// The air filter's element is torn, in a dusty field.
    Dust,
    /// The tank is filled to its brim and its cap's valves are blocked.
    Cap,
    /// Water has got into the tank.
    Water,
}

impl Trouble {
    /// Every trouble, in the bench's order.
    pub const ALL: [Self; 13] = [
        Self::None,
        Self::Belt,
        Self::Chaff,
        Self::Hose,
        Self::Injector,
        Self::Rings,
        Self::Oil,
        Self::Turbo,
        Self::FuelFilter,
        Self::Slope,
        Self::Dust,
        Self::Cap,
        Self::Water,
    ];

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::None => "nothing wrong",
            Self::Belt => "the fan belt is off",
            Self::Chaff => "chaff over the radiator",
            Self::Hose => "a hose has split",
            Self::Injector => "a dead injector",
            Self::Rings => "worn rings in one cylinder",
            Self::Oil => "the oil line is cut",
            Self::Turbo => "the turbocharger's shaft is gone",
            Self::FuelFilter => "a clogged fuel filter",
            Self::Slope => "on a slope with a low tank",
            Self::Dust => "a torn air filter in the dust",
            Self::Cap => "a full tank with a blocked cap",
            Self::Water => "water in the fuel",
        }
    }
}

/// What a crash has broken of an engine's circuits; as built, nothing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Broken {
    /// The holes in the radiator.
    pub radiator: SquareMeters,
    /// Whether the belt that turns the water pump and the fan is off.
    pub belt: bool,
    /// The hole in the fuel line after the lift pump.
    pub line: SquareMeters,
    /// The hole in the oil's line at the turbocharger.
    pub feed: SquareMeters,
}

impl Default for Broken {
    fn default() -> Self {
        Self { radiator: SquareMeters::ZERO, belt: false, line: SquareMeters::ZERO, feed: SquareMeters::ZERO }
    }
}

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TroubleReading {
    /// Time since the bench was built, s.
    pub time: f64,
    /// Crank speed, rpm.
    pub rpm: f64,
    /// The brake's torque, N·m, and what the engine gives at the crank over the last half second.
    pub brake: f64,
    /// Whether the starter turns it, and whether the key is on.
    pub cranking: bool,
    /// Whether the key is on.
    pub key: bool,
    /// The coolant at its gauge, the block's metal and the oil, °C.
    pub celsius: [f64; 3],
    /// The coolant left in the circuit, litres, and the header's pressure, bar.
    pub coolant: (f64, f64),
    /// The oil's pressure, bar, and what is left in the sump, litres.
    pub oil: (f64, f64),
    /// The boost over the atmosphere, bar.
    pub boost: f64,
    /// The share of its fuel the engine gets, the gas in its fuel filter, and the fuel in the tank, litres.
    pub fuel: (f64, f64, f64),
    /// The tank's vacuum, bar, how full of water the fuel filter's bowl is, 0 to 1, and the worst injector's share of what it should
    /// give.
    pub tank: (f64, f64, f64),
    /// The exhaust's smoke, g/s: black, white and blue.
    pub smoke: [f64; 3],
    /// The widest gasket hole, mm², how hard the pistons grip, 0 to 1, and the worst rings' gap over new ones'.
    pub harm: [f64; 3],
}

/// The engine, its circuits and its tank.
pub struct TroubledEngine {
    engine: Engine,
    net: Network<f64>,
    cooling: Cooling,
    lube: Lubrication,
    fuel: FuelSystem,
    service: Service,
    tank: Tank,
    tank_air: TankAir,
    trouble: Trouble,
    /// Its crank's angle and speed.
    shaft: (f64, f64),
    t_oil: f64,
    dust: f64,
    slope: f64,
    load: f64,
    key: bool,
    cranking: bool,
    shut: bool,
    asked: f64,
    time: f64,
    reading: TroubleReading,
}

/// The air about the bench, at `t` and half damp.
const fn outside(t: Kelvin) -> Outside {
    Outside { pressure: Pascals::new(101_325.0), temperature: t, humidity: 0.5 }
}

fn celsius(k: f64) -> f64 {
    k - 273.15
}

impl TroubledEngine {
    /// The engine warm and at rest, its key off, with nothing wrong. `None` if a part cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let governor = Governor::placed(SET, 0.0, INERTIA, 600.0, 6.0);
        let spec = four_five(Some(governor))?;
        let warm = Kelvin::from_celsius(85.0)?;
        let engine = Engine::new(spec, 0.3, 101_325.0, 293.15, warm.value()).ok()?;
        let mut net = Network::<f64>::new(Settings::default());
        let rated = RadiansPerSecond::new(RATED);
        let cooling = Cooling::lay(&mut net, &CoolingSpec::diesel(Watts::new(70e3), rated)?, warm);
        let oil = LubeSpec {
            displacement: CubicMetersPerRadian::from_cc_per_rev(20.0),
            filter_drop: Pascals::new(0.3e5),
            rated_speed: RATED,
            gallery: CubicMeters::new(0.5e-3),
            sump: (SquareMeters::new(0.09), CubicMeters::new(0.015), CubicMeters::new(0.012)),
        };
        let lube = Lubrication::lay(&mut net, &engine.spec.pump, &oil, HYDRAULIC_OIL);
        let most = KilogramsPerSecond::new(7.4e-3);
        let fuel = FuelSystem::lay(&mut net, &FuelSpec::diesel(most, rated, DIESEL, true, false), DIESEL);
        // SAE 15W-40, as the engine's friction has it.
        let grade = (SquareMetersPerSecond::new(110e-6), SquareMetersPerSecond::new(14.8e-6));
        let service = Service::new(0.17, Kilograms::new(OIL.0 * oil.sump.2.value()), grade);
        let box_tank = TankSpec {
            size: DVec3::new(0.9, 0.5, 0.5),
            density: DIESEL.density.value(),
            baffles: 1,
            pickup: DVec3::new(0.0, -0.24, 0.2),
        };
        let tank = Tank::new(box_tank, CubicMeters::new(FILLED));
        let tank_air = TankAir::new(&tank, &outside(Kelvin::STANDARD_AMBIENT));
        Some(Self {
            engine,
            net,
            cooling,
            lube,
            fuel,
            service,
            tank,
            tank_air,
            trouble: Trouble::None,
            shaft: (0.3, 0.0),
            t_oil: warm.value() + 5.0,
            dust: 0.0,
            slope: 0.0,
            load: 0.0,
            key: false,
            cranking: false,
            shut: false,
            asked: 0.0,
            time: 0.0,
            reading: TroubleReading::default(),
        })
    }

    /// The last step's reading.
    #[must_use]
    pub const fn reading(&self) -> TroubleReading {
        self.reading
    }

    /// What is wrong with it.
    #[must_use]
    pub const fn trouble(&self) -> Trouble {
        self.trouble
    }

    /// Makes `trouble` go wrong with it, with whatever went wrong before left as it stands.
    pub fn make(&mut self, trouble: Trouble) {
        self.trouble = trouble;
        match trouble {
            Trouble::None => {}
            Trouble::Belt => self.cooling.faults.belt = false,
            Trouble::Chaff => self.cooling.faults.covered = 0.9,
            Trouble::Hose => self.cooling.faults.hole = SquareMeters::new(2e-5),
            Trouble::Injector => {
                if let Some(c) = self.engine.condition_mut(1) {
                    c.injector = 0.0;
                }
            }
            Trouble::Rings => {
                if let Some(c) = self.engine.condition_mut(1) {
                    c.rings = 15.0;
                }
            }
            Trouble::Oil => self.lube.cut(&mut self.net, SquareMeters::new(5e-5)),
            Trouble::Turbo => self.engine.shaft.worn = 1.0,
            Trouble::FuelFilter => self.fuel.faults.clogged = 0.97,
            Trouble::Slope => {
                self.slope = SLOPE;
                self.tank.set_liquid(CubicMeters::new(0.5 * FILLED));
            }
            Trouble::Dust => (self.service.sound, self.dust) = (false, DUSTY),
            Trouble::Cap => {
                self.tank.set_liquid(CubicMeters::new(BRIM));
                self.tank_air.open(&self.tank, &outside(Kelvin::STANDARD_AMBIENT));
                self.tank_air.blocked = true;
            }
            Trouble::Water => self.tank_air.wet(CubicMeters::new(WATER)),
        }
    }

    /// Breaks what a crash reaches.
    pub fn wreck(&mut self, broken: &Broken) {
        let Broken { radiator, belt, line, feed } = *broken;
        (self.cooling.faults.hole, self.cooling.faults.depth) = (radiator, CORE);
        self.cooling.faults.belt &= !belt;
        self.fuel.faults.hole = line;
        self.lube.cut(&mut self.net, feed);
    }

    /// The fuel and the oil that run out of their lines, kg/s.
    #[must_use]
    pub fn spills(&self) -> [KilogramsPerSecond; 2] {
        let [fuel, oil] = [self.fuel.spills(&self.net), self.lube.spills(&self.net)];
        [fuel * DIESEL.density.value(), oil * OIL.0].map(|kg| KilogramsPerSecond::new(kg.max(0.0)))
    }

    /// Its turbocharger's turbine housing, the hottest thing a leak can drip on.
    #[must_use]
    pub fn housing(&self) -> Kelvin {
        Kelvin::new(self.engine.shaft.metal[0]).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// Lets it have run long as it runs now: its turbine housing as hot as its exhaust.
    pub const fn heat_through(&mut self) {
        self.engine.shaft.metal[0] = self.engine.t_exhaust;
    }

    /// Turns the key: starts it from rest, or cuts its fuel.
    pub fn turn_key(&mut self) {
        self.key = !self.key;
        self.cranking = self.key;
        self.shut = false;
    }

    /// Shuts the flap in its intake, or opens it.
    pub fn shut(&mut self) {
        self.shut = !self.shut;
    }

    /// Whether the flap in its intake is shut.
    #[must_use]
    pub const fn is_shut(&self) -> bool {
        self.shut
    }

    /// The brake's torque asked for, N·m.
    #[must_use]
    pub const fn load(&self) -> f64 {
        self.load
    }

    /// Sets the brake's torque, N·m.
    pub fn set_load(&mut self, load: f64) {
        self.load = load.clamp(0.0, MOST);
    }

    /// What the engine reads for the step.
    fn inputs(&self) -> Inputs {
        let (theta, omega) = self.shaft;
        let mut i = Inputs::warm(theta, omega, DT, 0.0);
        i.t_coolant = self.cooling.block(&self.net);
        i.t_oil = self.t_oil;
        i.oil_pressure = Some(self.lube.pressure(&self.net));
        i.fuel_supply = self.fuel.supply(&self.net);
        (i.fuel_on, i.shut) = (self.key, self.shut);
        self.service.feed(&mut i);
        i
    }

    /// One 240 Hz step; false if the network did not settle.
    pub fn step(&mut self) -> bool {
        let (theta, omega) = self.shaft;
        if omega > RELEASE {
            self.cranking = false;
        }
        let i = self.inputs();
        let out = self.engine.step(&i);
        let (stall, free) = STARTER;
        let (start, slope) = if self.cranking { (stall, stall / free) } else { (0.0, 0.0) };
        // An eddy-current brake: its torque comes up over the first 40 rad/s.
        let brake = self.load * (omega / 40.0).clamp(0.0, 1.0);
        let push = out.torque + start - brake;
        let mut next = (INERTIA * omega + DT * push) / (INERTIA + DT * (out.damping + slope));
        let still = (omega * next <= 0.0 || next.abs() < 0.05) && next.abs() < 1.0;
        if still && (out.gas + out.inertia + start).abs() <= out.hold {
            next = 0.0;
        }
        self.shaft = (theta + next * DT, next);
        let settled = self.step_circuits(&i, &out, next);
        self.time += DT;
        self.read(&out, brake);
        settled
    }

    /// The circuits, the oil's heat, the tank and the filter over the step the engine gave `out` in.
    fn step_circuits(&mut self, i: &Inputs, out: &kn_engine::engine::Outputs, omega: f64) -> bool {
        let dt = Seconds::new(DT);
        let (density, capacity) = (OIL.0, OIL.1);
        let [cooler, skin] = OIL.2;
        let water = self.cooling.coolant(&self.net);
        let to_water = cooler * (self.t_oil - water);
        self.t_oil += DT * (out.q_oil - to_water - skin * (self.t_oil - i.t_ambient)) / capacity;
        let warmth = Kelvin::new(i.t_ambient).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let air = (DVec3::ZERO, KilogramsPerCubicMeter::new(1.2), warmth);
        let heat = CoolingInputs { omega, heat: out.q_coolant, cooler: to_water, gas: out.gas_to_coolant, air };
        self.cooling.drive(&mut self.net, &heat, dt);
        self.lube.drive(&mut self.net, (omega.max(0.0), i.theta), self.engine.viscosity(self.t_oil) * i.oil_age);
        self.lube.lose(&mut self.net, CubicMeters::new((out.oil_lost + out.emissions.blue) * DT / density));

        let (sin, cos) = (libm::sin(self.slope), libm::cos(self.slope));
        self.tank.settle(9.806_65 * DVec3::new(0.0, cos, sin));
        self.asked = if self.key { out.fuel_asked } else { 0.0 };
        let feed = FuelInputs {
            omega,
            asked: self.asked,
            key: self.key,
            primer: 0.0,
            starved: self.tank.starved() || self.tank.liquid().value() <= 0.0,
            water: self.tank_air.drawn(&self.tank),
            tank: self.tank_air.gauge(),
            fuel: warmth,
        };
        let taken = self.fuel.drive(&mut self.net, &feed, dt);
        let (wet, share) = self.fuel.water();
        self.tank_air.take(wet);
        self.tank_air.step(&self.tank, &outside(warmth), warmth, dt);
        self.eat_injectors(share * self.asked.max(0.0) / DIESEL.density.value() * DT);
        self.tank.set_liquid(CubicMeters::new((self.tank.liquid().value() - taken.value()).max(0.0)));
        let t_oil = Kelvin::new(self.t_oil).unwrap_or(Kelvin::STANDARD_AMBIENT);
        self.service.run(&mut self.engine, (out, t_oil), KilogramsPerCubicMeter::new(self.dust), dt);
        self.net.step(dt).is_ok_and(|r| r.converged)
    }

    /// `water` through its injectors, m³, shared among them, eats them away.
    fn eat_injectors(&mut self, water: f64) {
        let cylinders = self.engine.spec.geometry.cylinders;
        let share = water / f64::from(u32::try_from(cylinders).unwrap_or(1)) / EATS;
        for k in 0..cylinders {
            if let Some(c) = self.engine.condition_mut(k) {
                c.injector = (c.injector - share).max(0.0);
            }
        }
    }

    fn read(&mut self, out: &kn_engine::engine::Outputs, brake: f64) {
        let cylinders = self.engine.spec.geometry.cylinders;
        let worst = |of: fn(&kn_engine::engine::Condition) -> f64| {
            (0..cylinders).filter_map(|k| self.engine.condition(k)).map(of).fold(0.0, f64::max)
        };
        let harm = [1e6 * worst(|c| c.gasket), self.engine.grip, worst(|c| c.rings)];
        let e = &out.emissions;
        let litres = |v: CubicMeters| 1e3 * v.value();
        self.reading = TroubleReading {
            time: self.time,
            rpm: self.shaft.1 * 30.0 / PI,
            brake,
            cranking: self.cranking,
            key: self.key,
            celsius: [self.cooling.coolant(&self.net), self.cooling.block(&self.net), self.t_oil].map(celsius),
            coolant: (litres(self.cooling.liquid(&self.net)), self.cooling.pressure(&self.net) / 1e5),
            oil: (self.lube.pressure(&self.net) / 1e5, litres(self.lube.sump(&self.net))),
            boost: (self.engine.air.p_boost - 101_325.0) / 1e5,
            fuel: (self.fuel.supply(&self.net), self.fuel.air()[1], litres(self.tank.liquid())),
            tank: (
                -self.tank_air.gauge().value() / 1e5,
                self.fuel.bowl_filled(),
                (0..cylinders).filter_map(|k| self.engine.condition(k)).map(|c| c.injector).fold(1.0, f64::min),
            ),
            smoke: [e.black, e.white, e.blue].map(|kg| 1e3 * kg),
            harm,
        };
    }

    /// Runs `seconds` more; false if the network ever failed to settle.
    pub fn run(&mut self, seconds: f64) -> bool {
        let end = self.time + seconds;
        let mut settled = true;
        while self.time < end - 0.5 * DT {
            settled &= self.step();
        }
        settled
    }
}

#[cfg(test)]
mod tests;
