//! Bench 1's sixth station: a petrol engine on a dynamometer that holds its speed (`machines-engines.md` §2 to §4), run on one fuel after
//! another.
//!
//! - **A V8** of 5.3 L with a controller, a catalyst and the gear that rests four of its eight at a light load; or **a nine-cylinder radial**
//!   of 16 L, on a carburettor and magnetos, with none of them.
//! - **The fuels**: petrol, E85, neat ethanol, LPG and natural gas. Each gives what its heat, the air it leaves room for and its cold charge
//!   make of it. On a morning at −5 °C the ethanol will not light until the block is warmed.
//! - **A dead plug** sends its cylinder's charge into the catalyst, which burns it there. **A leaking manifold** lets air in before the
//!   oxygen sensor, whose controller gives too much fuel for it.

use core::f64::consts::PI;

use kn_engine::air::AirPath;
use kn_engine::combustion::Timing;
use kn_engine::engine::{Engine, EngineSpec, Injection, Inputs, Spark, Thermal};
use kn_engine::exhaust::{Emissions, Runner, ThreeWay};
use kn_engine::friction::{ChenFlynn, OilGrade, OilPump};
use kn_engine::spec::{Cycle, Fuel, Geometry, Layout};
use kn_units::Meters;

const DT: f64 = 1.0 / 240.0;
const RPM: f64 = PI / 30.0;
/// The day's air, and a cold morning's, K.
const AIR: [f64; 2] = [293.15, 268.15];
/// How much heat its block and its water hold for each litre, J/K, where its thermostat holds them, K, and what a block heater gives, W for
/// each litre (estimates).
const BLOCK: (f64, f64, f64) = (12e3, 363.15, 150.0);
/// What a manifold leaks by, m².
const LEAK: f64 = 4.0e-5;
/// The dynamometer's grip, N·m for each rad/s over its set speed for each litre, and what its rotor weighs, kg·m².
const GRIP: f64 = 25.0;
const ROTOR: f64 = 0.5;
/// The starter's stall torque, N·m for each litre, and its free speed, rad/s, at the crank; it lets go at 400 rpm.
const STARTER: (f64, f64) = (90.0, 30.0);
const RELEASE: f64 = 400.0 * RPM;
/// How long its reading evens out over, s.
const EVENS: f64 = 0.5;

/// The fuels it can be run on, by name.
pub const FUELS: [&str; 5] = ["petrol, 95 octane", "E85", "neat ethanol", "LPG", "natural gas"];

/// The `n`th of [`FUELS`].
#[must_use]
pub fn fuel(n: usize) -> Fuel {
    match n % FUELS.len() {
        0 => Fuel::petrol(95.0),
        1 => Fuel::ethanol(0.85, 95.0),
        2 => Fuel::ethanol(1.0, 95.0),
        3 => Fuel::propane(),
        _ => Fuel::methane(),
    }
}

/// Which engine stands on it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Make {
    /// The V8.
    #[default]
    Eight,
    /// The radial.
    Nine,
}

impl Make {
    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Eight => "a 5.3 L V8",
            Self::Nine => "a 16 L nine-cylinder radial",
        }
    }

    /// The speeds its dynamometer holds it at, rpm.
    #[must_use]
    pub const fn speeds(self) -> &'static [f64] {
        match self {
            Self::Eight => &[900.0, 1_800.0, 3_000.0, 4_500.0],
            Self::Nine => &[700.0, 1_200.0, 1_700.0, 2_200.0],
        }
    }

    /// What it is built from: the V8 an estimate of a common pushrod one's; the radial one of the class of the Pratt & Whitney R-985's cylinders
    /// (132 mm square), without its blower.
    fn spec(self) -> Option<EngineSpec> {
        let m = Meters::new;
        let four = Cycle::FourStroke;
        let (geometry, layout) = match self {
            Self::Eight => (Geometry::new(m(0.096), m(0.092), m(0.155), 10.5, 8, four).ok()?, Layout::Vee(0.5 * PI)),
            Self::Nine => (Geometry::new(m(0.132), m(0.132), m(0.260), 7.0, 9, four).ok()?, Layout::Radial(1)),
        };
        let litres = 1e3 * geometry.displacement().value();
        let modern = self == Self::Eight;
        let size = litres / 5.3;
        let rated = if modern { 0.27 } else { 0.32 };
        Some(EngineSpec {
            geometry,
            layout,
            fuel: Fuel::petrol(95.0),
            timing: Timing::four_stroke(),
            air: AirPath {
                filter: 2_500.0 / libm::pow(rated, 1.75),
                blower: None,
                turbo: None,
                intercooler: 0.0,
                intercooler_loss: 0.0,
                throttle: 5.0e-3 * size.min(2.0),
                idle: 2.5e-5 * size,
                egr: 0.0,
                egr_cooler: 0.0,
                boost_volume: 2e-3 * size,
                intake_volume: 6e-3 * size,
                exhaust_volume: 4e-3 * size,
                tailpipe: 5e-3 * size,
            },
            breathing: if modern { 0.90 } else { 0.80 },
            tuning: None,
            friction: ChenFlynn::petrol(),
            oil: if modern { OilGrade::sae_5w30() } else { OilGrade::sae_15w40() },
            pump: OilPump::sized(4.0e5, 300.0, 5.0e5),
            reciprocating: if modern { 0.7 } else { 2.2 },
            balance_shafts: false,
            inertia: 0.3 * size * size,
            leak: 3e-6,
            injection: Injection::common_rail(0.0),
            spark: Spark {
                knock_control: modern,
                lambda: if modern { 1.0 } else { 0.87 },
                duration: if modern { 55.0 } else { 65.0 } * PI / 180.0,
                ..Spark::typical(if modern { 24.0 } else { 25.0 })
            },
            boost: None,
            thermal: Thermal::default(),
            governor: None,
        })
    }
}

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PetrolReading {
    /// Time since it was built, s.
    pub time: f64,
    /// Its speed, rpm, its brake torque, N·m, and its power, kW.
    pub rpm: f64,
    /// See above.
    pub torque: f64,
    /// See above.
    pub power: f64,
    /// Its fuel, kg/h, and what of its fuel's heat reaches the brake.
    pub fuel: (f64, f64),
    /// The pressure in its intake, bar.
    pub intake: f64,
    /// Its mixture: the air over what its fuel needs.
    pub lambda: f64,
    /// The share of its cylinders at work.
    pub working: f64,
    /// How far its controller has taken its spark back from knock, degrees.
    pub retard: f64,
    /// Its water and the gas at its ports, °C.
    pub celsius: [f64; 2],
    /// Its NOx and its unburnt fuel, out of its engine and out of its tailpipe, mg/s.
    pub nox: [f64; 2],
    /// See above.
    pub unburnt: [f64; 2],
    /// Its catalyst, if it has one: its heat, °C, how far it has aged and whether it has melted.
    pub catalyst: Option<(f64, f64, bool)>,
    /// Whether the starter turns it, whether its key is on, and whether it fires.
    pub cranking: bool,
    /// See above.
    pub key: bool,
    /// See above.
    pub fires: bool,
}

/// The engine on its dynamometer.
pub struct PetrolStand {
    engine: Engine,
    make: Make,
    fuel: usize,
    /// Its manifold and its pipe, and the catalyst behind them.
    pipes: [Runner; 2],
    catalyst: Option<ThreeWay>,
    shaft: (f64, f64),
    set: usize,
    throttle: f64,
    key: bool,
    cranking: bool,
    cold: bool,
    heated: bool,
    leaks: bool,
    water: f64,
    reading: PetrolReading,
}

impl PetrolStand {
    /// `make` on the `n`th of [`FUELS`], warm and at rest. `None` if its engine cannot be built.
    #[must_use]
    pub fn new(make: Make, n: usize) -> Option<Self> {
        let spec = EngineSpec { fuel: fuel(n), ..make.spec()? };
        let litres = 1e3 * spec.geometry.displacement().value();
        let [day, _] = AIR;
        let mut engine = Engine::new(spec, 0.3, 101_325.0, day, BLOCK.1).ok()?;
        let modern = make == Make::Eight;
        if modern {
            engine.fit_resting();
        }
        let bore = 0.05 * libm::sqrt(0.5 * litres);
        Some(Self {
            engine,
            make,
            fuel: n % FUELS.len(),
            pipes: [Runner::manifold(litres, 600.0, day), Runner::pipe(bore, 0.6, 0.0015, day)],
            catalyst: modern.then(|| ThreeWay::sized(litres, 0.27, day)),
            shaft: (0.3, 0.0),
            set: 1,
            throttle: 0.02,
            key: false,
            cranking: false,
            cold: false,
            heated: false,
            leaks: false,
            water: BLOCK.1,
            reading: PetrolReading { lambda: 1.0, working: 1.0, ..PetrolReading::default() },
        })
    }

    /// Its engine, to read.
    #[must_use]
    pub const fn engine(&self) -> &Engine {
        &self.engine
    }

    /// The last step's reading.
    #[must_use]
    pub const fn reading(&self) -> &PetrolReading {
        &self.reading
    }

    /// Which engine it is, and its fuel's name.
    #[must_use]
    pub fn name(&self) -> (Make, &'static str) {
        (self.make, FUELS.get(self.fuel).copied().unwrap_or("petrol"))
    }

    /// Turns its key: the starter turns it, or its fuel and its sparks stop.
    pub const fn turn_key(&mut self) -> bool {
        self.key = !self.key;
        self.cranking = self.key;
        self.key
    }

    /// The speed its dynamometer holds, rpm.
    #[must_use]
    pub fn held(&self) -> f64 {
        self.make.speeds().get(self.set).copied().unwrap_or(1_800.0)
    }

    /// Holds it a step faster or slower.
    pub fn hold(&mut self, faster: bool) -> f64 {
        let last = self.make.speeds().len() - 1;
        self.set = if faster { (self.set + 1).min(last) } else { self.set.saturating_sub(1) };
        self.held()
    }

    /// Its throttle, a share of open: each step doubles or halves it, as a throttle's pull goes.
    pub fn press(&mut self, more: bool) -> f64 {
        self.throttle = if more { (2.0 * self.throttle).min(1.0) } else { (0.5 * self.throttle).max(0.0025) };
        self.throttle
    }

    /// How far its throttle stands open.
    #[must_use]
    pub const fn throttle(&self) -> f64 {
        self.throttle
    }

    /// Fills it with the next of [`FUELS`]; its name.
    pub fn next_fuel(&mut self) -> &'static str {
        self.fuel = (self.fuel + 1) % FUELS.len();
        self.engine.spec.fuel = fuel(self.fuel);
        self.engine.retard = 0.0;
        self.name().1
    }

    /// Lets its cylinders rest at a light load, or keeps them all at work; says which, where it can.
    pub fn rest(&mut self) -> Option<bool> {
        let r = self.engine.resting.as_mut()?;
        r.on = !r.on;
        Some(r.on)
    }

    /// Pulls the lead off its next plug, up to three, then puts them all back; how many are off.
    pub fn pull_plug(&mut self) -> usize {
        let n = self.engine.spec.geometry.cylinders;
        let off = (0..n).filter(|k| self.engine.condition(*k).is_some_and(|c| !c.spark)).count();
        for k in 0..n {
            if let Some(c) = self.engine.condition_mut(k) {
                c.spark = if off >= 3 { true } else { k > off };
            }
        }
        if off >= 3 { 0 } else { off + 1 }
    }

    /// Cracks its exhaust manifold, or mends it; says whether it leaks.
    pub const fn crack(&mut self) -> bool {
        self.leaks = !self.leaks;
        self.leaks
    }

    /// Lets it stand out all night at −5 °C, or a mild day through; says whether it is cold.
    pub fn stand(&mut self) -> bool {
        self.cold = !self.cold;
        (self.key, self.cranking) = (false, false);
        self.shaft.1 = 0.0;
        self.water = self.air();
        for c in &mut self.pipes {
            c.metal = self.water;
        }
        if let Some(c) = &mut self.catalyst {
            c.t = self.water;
        }
        self.engine.soak(0.0, (self.water, self.water));
        self.cold
    }

    /// Plugs its block heater in, or out; says whether it is in.
    pub const fn heat(&mut self) -> bool {
        self.heated = !self.heated;
        self.heated
    }

    /// Fits it with a new catalyst.
    pub fn renew(&mut self) -> bool {
        let Some(c) = &mut self.catalyst else { return false };
        (c.aged, c.melted) = (0.0, false);
        true
    }

    fn air(&self) -> f64 {
        let [day, morning] = AIR;
        if self.cold { morning } else { day }
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let (theta, omega) = self.shaft;
        self.cranking &= omega < RELEASE;
        let air = self.air();
        let drop = self.catalyst.map_or(0.0, |c| c.drop);
        let i = Inputs {
            t_ambient: air,
            t_coolant: self.water,
            t_oil: self.water,
            fuel_on: self.key,
            back_pressure: drop,
            exhaust_leak: if self.leaks { LEAK } else { 0.0 },
            ..Inputs::warm(theta, omega, DT, self.throttle)
        };
        let released = self.engine.books.released;
        let burnt = self.engine.books.chemical;
        let out = self.engine.step(&i);
        let litres = 1e3 * self.engine.spec.geometry.displacement().value();
        let (stall, free) = (STARTER.0 * litres, STARTER.1);
        let (start, slope) = if self.cranking { (stall, stall / free) } else { (0.0, 0.0) };
        // The dynamometer holds it back from past its set speed.
        let grip = if omega > self.held() * RPM { GRIP * litres } else { 0.0 };
        let inertia = ROTOR + self.engine.spec.inertia;
        let push = out.torque + start + grip * self.held() * RPM;
        let mut next = (inertia * omega + DT * push) / (inertia + DT * (out.damping + slope + grip));
        let still = (omega * next <= 0.0 || next.abs() < 0.05) && next.abs() < 1.0;
        if still && (out.gas + out.inertia + start).abs() <= out.hold {
            next = 0.0;
        }
        self.shaft = (theta + next * DT, next);
        let braked = grip * (next - self.held() * RPM);
        self.warm(out.q_coolant, litres, air);
        let e = out.emissions;
        let t = self.pipes.iter_mut().fold(e.temperature, |t, p| p.step(e.flow, t, (air, 5.0), DT));
        let at = Emissions { temperature: t, ..e };
        let tail = self.catalyst.as_mut().map_or(at, |c| c.step(&at, DT));
        let gave = (self.engine.books.released - released, self.engine.books.chemical - burnt);
        self.read((&e, &tail), (next, braked), gave);
    }

    /// Its block and its water, on what its walls and its heater give them.
    fn warm(&mut self, walls: f64, litres: f64, air: f64) {
        let (holds, thermostat, heater) = BLOCK;
        let plugged = if self.heated { heater * litres } else { 0.0 };
        let cools = 2.0 * litres * (self.water - air);
        self.water = (self.water + (walls + plugged - cools) * DT / (holds * litres)).min(thermostat);
    }

    fn read(&mut self, (e, tail): (&Emissions, &Emissions), (omega, braked): (f64, f64), (released, fed): (f64, f64)) {
        let r = &mut self.reading;
        let even = |was: &mut f64, now: f64| *was += (now - *was) * DT / (EVENS + DT);
        r.time += DT;
        r.rpm = omega / RPM;
        even(&mut r.torque, braked);
        r.power = 1e-3 * r.torque * omega;
        let lhv = self.engine.spec.fuel.lhv;
        even(&mut r.fuel.0, 3_600.0 * fed / lhv / DT);
        r.fuel.1 = if r.fuel.0 > 0.01 { 1e3 * r.power * 3_600.0 / (r.fuel.0 * lhv) } else { 0.0 };
        (r.intake, r.lambda) = (self.engine.air.p_intake / 1e5, self.engine.lambda);
        (r.working, r.retard) = (self.engine.working(), self.engine.retard.to_degrees());
        r.celsius = [self.water, self.engine.t_exhaust].map(|k| k - 273.15);
        for (k, x) in [e, tail].into_iter().enumerate() {
            for (sums, now) in [(&mut r.nox, x.nox), (&mut r.unburnt, x.unburnt)] {
                if let Some(sum) = sums.get_mut(k) {
                    even(sum, 1e6 * now);
                }
            }
        }
        r.catalyst = self.catalyst.map(|c| (c.t - 273.15, c.aged, c.melted));
        (r.cranking, r.key) = (self.cranking, self.key);
        r.fires = self.key && if fed > 0.0 { released > 0.05 * fed } else { r.fires };
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.reading.time + seconds;
        while self.reading.time < end - 0.5 * DT {
            self.step();
        }
    }
}

#[cfg(test)]
mod tests;
