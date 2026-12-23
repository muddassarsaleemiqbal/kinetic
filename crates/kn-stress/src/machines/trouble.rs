//! Bench 1's third station (`machines-engines.md` §2 to §5): MECH-05's diesel with everything it lives on, each a placed
//! circuit in one network: its cooling, its oil and its fuel from a tank, with its air filter and its hours. It stands
//! against a brake, and one thing after another can be made to go wrong with it; what follows, follows from the circuits.
//!
//! Each step the circuits' last state feeds the engine (`t_coolant`, `oil_pressure`, `fuel_supply`, `filter`, `oil_age`), the
//! engine's shaft takes its torque and the brake's, and what the engine gave drives the circuits for the network's step.

use core::f64::consts::PI;

use kn_corrosion::Grime;
use kn_couple_machines::{EngineRoom, EngineWreck, Surroundings};
use kn_couple_weather::Grille;
use kn_engine::engine::{Engine, Inputs};
use kn_engine::exhaust::{Emissions, Mouth, Outside as Morning, RainCap, Runner};
use kn_engine::governor::Governor;
use kn_math::DVec3;
use kn_net::fluid::DIESEL;
use kn_storage::tank::{Shape, Tank, TankSpec};
use kn_units::{
    CubicMeters, Kelvin, KilogramsPerCubicMeter, KilogramsPerSecond, KilogramsPerSquareMeter, Meters, RadiansPerSecond,
    Seconds,
};

use super::specs::four_five;

mod kinds;
pub use kinds::Trouble;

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
/// The air it draws at its rating, kg/s.
const AIR: f64 = 0.17;
/// Its EGR valve's opening, m², and its cooler's effectiveness (estimates: nearly a quarter of a part load's charge).
const RETURNS: (f64, f64) = (6.0e-4, 0.8);
/// The dust in a field behind a harvester, kg/m³ (estimate).
const DUSTY: f64 = 1e-3;
/// How deep the tank is filled, m³, and how steep the bench's slope is, rad.
const FILLED: f64 = 0.030;
const SLOPE: f64 = 0.44;
/// A cold morning, K.
const COLD: f64 = 253.15;
/// A ground blizzard: its air, K, and the snow blowing in it at a machine's height, kg/m³ (an estimate for a gale over fresh snow).
const BLOWING: (f64, f64) = (263.15, 8e-3);
/// The gale it faces in that, m/s.
const GALE: f64 = 14.0;
/// The panel in its stack's way: how far on from the rim and how far off the jet's axis, m.
const PANEL: [f64; 2] = [0.4, 0.05];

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
    /// Coolant blown out as steam, g/s, what stands on the wettest piston, cm³, and the water in the oil, a share of it.
    pub water: [f64; 3],
    /// Whether a piston stands on water, and how much its rod is bent by, mm.
    pub locked: (bool, f64),
    /// The exhaust where it leaves its stack.
    pub stack: StackReading,
    /// The widest gasket hole, mm², how hard the pistons grip, 0 to 1, and the worst rings' gap over new ones'.
    pub harm: [f64; 3],
    /// The belt: the share of their speed its pump, fan and alternator turn at, how far worn it is, and its heat, °C over the air's.
    pub belt: (f64, f64, f64),
    /// How much of its radiator's grille snow has filled, 0 to 1.
    pub grille: f64,
    /// The soot filter: what it holds, g/L, its heat, °C, its line's back pressure, bar.
    pub filter: [f64; 3],
    /// Whether it is being burnt clean, and whether it has cracked.
    pub burning: (bool, bool),
    /// Its NOx: out of the engine and out of the tailpipe, mg/s.
    pub nox: [f64; 2],
    /// The share of its charge that is exhaust let back in, how far its valve stands open, and what its cooler has left.
    pub egr: [f64; 3],
    /// Its DEF: how full the tank is, how much of that is thawed, and the most of its rack the engine is allowed for it.
    pub def: [f64; 3],
    /// How far dust has eaten its compressor's blades, and what leaks out of its manifold, g/s.
    pub blades: f64,
    /// See above.
    pub leaks: f64,
}

/// What the bench shows of its stack.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StackReading {
    /// The gas's speed, m/s, and its temperature, °C.
    pub gas: (f64, f64),
    /// The share of the light its smoke stops across the mouth.
    pub dark: f64,
    /// Where its steam starts and ends, m from the mouth, none where none shows.
    pub steam: Option<[f64; 2]>,
    /// How far its rain cap stands open, degrees.
    pub cap: f64,
    /// Its manifold's temperature, °C, and whether it shows red in the dark.
    pub manifold: (f64, bool),
    /// How black the exhaust has made the panel in its way, 0 to 1.
    pub blackened: f64,
}

/// The engine, its circuits and its tank.
pub struct TroubledEngine {
    engine: Engine,
    room: EngineRoom,
    /// Its manifold, and the panel in its stack's jet.
    manifold: Runner,
    panel: Grime,
    trouble: Trouble,
    /// Its crank's angle and speed.
    shaft: (f64, f64),
    dust: f64,
    slope: f64,
    load: f64,
    key: bool,
    cranking: bool,
    shut: bool,
    time: f64,
    reading: TroubleReading,
    cap: RainCap,
    /// The air about it, K, and the snow that drifts in it, kg/m³, into the grille before its radiator.
    air: f64,
    drifts: f64,
    grille: Grille,
}

fn celsius(k: f64) -> f64 {
    k - 273.15
}

impl TroubledEngine {
    /// Its engine, to read.
    #[must_use]
    pub const fn engine(&self) -> &Engine {
        &self.engine
    }

    /// The engine warm and at rest, its key off, with nothing wrong. `None` if a part cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let governor = Governor::placed(SET, 0.0, INERTIA, 600.0, 6.0);
        let spec = four_five(Some(governor))?;
        let warm = Kelvin::from_celsius(85.0)?;
        let mut engine = Engine::new(spec, 0.3, 101_325.0, 293.15, warm.value()).ok()?;
        engine.fit_recirculation(RETURNS.0, RETURNS.1);
        let box_tank = TankSpec {
            shape: Shape::Box,
            walls: 0,
            size: DVec3::new(0.9, 0.5, 0.5),
            density: DIESEL.density.value(),
            baffles: 1,
            pickup: DVec3::new(0.0, -0.24, 0.2),
        };
        let tank = Tank::new(box_tank, CubicMeters::new(FILLED));
        let rating = (KilogramsPerSecond::new(AIR), RadiansPerSecond::new(RATED));
        let room = EngineRoom::diesel(&engine, rating, tank, warm)?;
        Some(Self {
            engine,
            room,
            manifold: Runner::manifold(4.5, RATED, warm.value()),
            panel: Grime::default(),
            trouble: Trouble::None,
            shaft: (0.3, 0.0),
            dust: 0.0,
            slope: 0.0,
            load: 0.0,
            key: false,
            cranking: false,
            shut: false,
            time: 0.0,
            reading: TroubleReading::default(),
            cap: RainCap::new(Mouth::sized(4.5, RATED)),
            air: Kelvin::STANDARD_AMBIENT.value(),
            drifts: 0.0,
            grille: Grille::radiator(),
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
            Trouble::Slope => {
                self.slope = SLOPE;
                self.room.tank.set_liquid(CubicMeters::new(0.5 * FILLED));
            }
            Trouble::Dust => (self.room.service.sound, self.dust) = (false, DUSTY),
            Trouble::Frost => {
                self.air = COLD;
                self.room.exhaust.def.soak(Kelvin::new(COLD).unwrap_or(Kelvin::STANDARD_AMBIENT));
            }
            Trouble::Snow => (self.air, self.drifts) = (BLOWING.0, BLOWING.1),
            _ => trouble.strike(&mut self.engine, &mut self.room),
        }
    }

    /// Breaks what a crash reaches.
    pub fn wreck(&mut self, broken: &EngineWreck) {
        self.room.wreck(broken);
    }

    /// The fuel and the oil that run out of their lines, kg/s.
    #[must_use]
    pub fn spills(&self) -> [KilogramsPerSecond; 2] {
        self.room.spills()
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
        i.t_ambient = self.air;
        (i.fuel_on, i.shut) = (self.key, self.shut);
        self.room.feed(&mut i);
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
        let (sin, cos) = (libm::sin(self.slope), libm::cos(self.slope));
        let felt = 9.806_65 * DVec3::new(0.0, cos, sin);
        self.room.tank.settle(felt);
        let wind = if self.drifts > 0.0 { DVec3::NEG_X * GALE } else { DVec3::ZERO };
        let dust = KilogramsPerCubicMeter::new(self.dust);
        let around = Surroundings { felt, dust, wind, ..Surroundings::still() };
        self.snow();
        let settled = self.room.run(&mut self.engine, (&i, &out), next, &around, Seconds::new(DT));
        self.time += DT;
        self.read(&out, brake);
        settled
    }

    /// The snow drifting at it goes into its grille with the radiator's air, and covers what of the radiator it has filled.
    fn snow(&mut self) {
        if self.drifts <= 0.0 {
            return;
        }
        let air = Kelvin::new(self.air).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let (core, drawn) = self.room.cooling.face(&self.room.net);
        self.grille.step(
            (air, KilogramsPerCubicMeter::new(self.drifts)),
            drawn,
            (core, Meters::ZERO),
            Seconds::new(DT),
        );
        self.room.cooling.faults.covered = self.grille.covered();
    }

    fn read(&mut self, out: &kn_engine::engine::Outputs, brake: f64) {
        let cylinders = self.engine.spec.geometry.cylinders;
        let worst = |of: fn(&kn_engine::engine::Condition) -> f64| {
            (0..cylinders).filter_map(|k| self.engine.condition(k)).map(of).fold(0.0, f64::max)
        };
        let room = &self.room;
        let harm = [1e6 * worst(|c| c.gasket), self.engine.grip, worst(|c| c.rings)];
        let (e, line) = (&out.emissions, &room.exhaust.state);
        let fires = 0.25 * self.engine.spec.geometry.count() * self.shaft.1.max(0.0) / PI;
        let morning = Morning { pressure: 101_325.0, temperature: self.air, humidity: 0.8 };
        let clean = Emissions { temperature: line.t_dpf, black: room.exhaust.past() * e.black, ..*e };
        let breath = self.cap.mouth.breathe(&clean, fires, &morning);
        self.cap.step(&breath, 9.806_65, DT);
        self.manifold.step(e.flow, self.engine.t_exhaust, (self.air, 0.0), DT);
        let lays = self.cap.mouth.plume(&clean, &breath, &morning).at(PANEL[0], PANEL[1]).blackens(self.air);
        self.panel.settle(KilogramsPerSquareMeter::ZERO, KilogramsPerSquareMeter::new(lays * DT));
        let litres = |v: CubicMeters| 1e3 * v.value();
        self.reading = TroubleReading {
            time: self.time,
            rpm: self.shaft.1 * 30.0 / PI,
            brake,
            cranking: self.cranking,
            key: self.key,
            celsius: [room.cooling.coolant(&room.net), room.cooling.block(&room.net), room.oil().value()].map(celsius),
            coolant: (litres(room.cooling.liquid(&room.net)), room.cooling.pressure(&room.net) / 1e5),
            oil: (room.lube.pressure(&room.net) / 1e5, litres(room.lube.sump(&room.net))),
            boost: (self.engine.air.p_boost - 101_325.0) / 1e5,
            fuel: (room.fuel.supply(&room.net), room.fuel.air()[1], litres(room.tank.liquid())),
            tank: (
                -room.tank_air.gauge().value() / 1e5,
                room.fuel.bowl_filled(),
                (0..cylinders).filter_map(|k| self.engine.condition(k)).map(|c| c.injector).fold(1.0, f64::min),
            ),
            smoke: [clean.black, e.white, e.blue].map(|kg| 1e3 * kg),
            water: [1e3 * e.steam, 1e6 * worst(|c| c.pool) / 1_030.0, room.service.oil.water()],
            locked: (out.locked, 1e3 * worst(|c| c.rod)),
            stack: StackReading {
                gas: (breath.speed, celsius(breath.temperature)),
                dark: 1.0 - breath.smoke.iter().map(|s| 1.0 - s).product::<f64>(),
                steam: breath.steam.map(|s| s.reach),
                cap: self.cap.swing.0.to_degrees(),
                manifold: (celsius(self.manifold.metal), self.manifold.glows()),
                blackened: self.panel.looks().soot,
            },
            harm,
            belt: (room.belt.share(), room.belt.worn().0, room.belt.warmer()),
            grille: self.grille.covered(),
            filter: [room.exhaust.load().value(), celsius(line.t_dpf), line.back_pressure / 1e5],
            burning: (room.exhaust.control.is_burning(), line.broken),
            nox: self.reading.nox,
            egr: [
                self.engine.air.x_egr,
                self.engine.recirculator.map_or(0.0, |r| r.open),
                self.engine.recirculator.map_or(1.0, |r| r.cools()),
            ],
            def: [room.exhaust.def.level(), room.exhaust.def.thawed(), room.exhaust.def.allows()],
            blades: self.engine.shaft.blades,
            leaks: 1e3 * out.exhaust_lost,
        };
        // The cylinders give it in puffs: a lamp shows a second's mean.
        for (sum, now) in self.reading.nox.iter_mut().zip([e.nox, line.nox]) {
            *sum += (1e6 * now - *sum) * DT / (1.0 + DT);
        }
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
