//! Bench 1's fourth station: a rotary mower on its own air-cooled engine (`machines-engines.md` §5): a 190 cm³ petrol single, the
//! fan on its flywheel blowing its fins, its governor holding its blade at 3,000 rpm through whatever grass it meets.
//!
//! Grass mats over the fan's screen as it cuts, faster the thicker it stands, until somebody wipes it off: then the fins,
//! the oil and the piston go up with it, the oil thins until it holds no pressure, and the bearings seize. Nothing here says so;
//! it follows from the fins ([`AirCooled`]) and the engine's own oil and walls.
//!
//! Its spark comes from the magnet in its flywheel, so it wants no battery and has less of it the slower its cord is pulled. A lead wet
//! through, or the soot of hours of idling on its rich mixture, leads that away, and one pull after another does nothing.

use core::f64::consts::PI;

use kn_couple_machines::{AirCooled, AirCooledSpec};
use kn_engine::air::AirPath;
use kn_engine::combustion::Timing;
use kn_engine::engine::{Engine, EngineSpec, Injection, Inputs, Plug, Source, Spark, Thermal};
use kn_engine::friction::{ChenFlynn, OilGrade, OilPump};
use kn_engine::governor::{Flyweights, Governor};
use kn_engine::spec::{Cycle, Fuel, Geometry, Layout};
use kn_units::{Kelvin, KilogramsPerCubicMeter, Meters, RadiansPerSecond, Seconds, Watts};

const DT: f64 = 1.0 / 240.0;
/// The speed its governor holds, rad/s, and what a pull on its cord brings it to and for how long: an arm's length of cord off a
/// 60 mm drum.
const SET: f64 = 3_000.0 * PI / 30.0;
const PULL: (f64, f64) = (700.0 * PI / 30.0, 0.5);
/// The blade's and the flywheel's inertia, kg·m².
const INERTIA: f64 = 0.020;
/// How far its governor's weights let it fall from nothing to all it has, a share of its speed, and how much of it the gum in an old one's
/// linkage swallows (estimates).
const DROOP: f64 = 0.08;
const GUM: f64 = 0.03;
/// The speed its flywheel's magnet gives half of its voltage at, rad/s (an estimate: such engines start at some 350 rpm).
const MAGNET: f64 = 800.0 * PI / 30.0;
/// How hot its plug runs beside a car's for the same heat: a small engine that works at one speed gets a hot one, or it fouls (estimate).
const HOT: f64 = 2.0;
/// The gap of a plug three hundred hours old, m, and what its soot lets away, S.
const OLD: (f64, f64) = (1.1e-3, 1.5e-6);
/// The heat its walls give its fins at full load, which those are sized for, W.
const FINNED: f64 = 2.5e3;
/// What the blade takes at the governed speed from the air alone, N·m, and what the thickest grass takes besides.
const BLADE: f64 = 1.2;
const THICK: f64 = 6.5;
/// How long the thickest grass takes to mat the screen over, s, and how much of it that covers (estimates).
const MATS: (f64, f64) = (240.0, 0.95);
/// The air on a summer's day, K.
const SUMMER: f64 = 303.15;

/// A 190 cm³ side-shaft single, 68 by 52 mm at 8.5:1 on 87 octane, carburetted rich, its spark fixed at 25° (estimates of the class:
/// decisions §243's garden engine at a mower's size). Its walls give their heat straight to aluminium fins, with no water's film.
fn spec() -> Option<EngineSpec> {
    let geometry =
        Geometry::new(Meters::new(0.068), Meters::new(0.052), Meters::new(0.090), 8.5, 1, Cycle::FourStroke).ok()?;
    Some(EngineSpec {
        geometry,
        layout: Layout::Inline,
        fuel: Fuel::petrol(87.0),
        timing: Timing::four_stroke(),
        air: AirPath {
            filter: 0.0,
            blower: None,
            turbo: None,
            intercooler: 0.0,
            intercooler_loss: 0.0,
            throttle: 2.4e-4,
            idle: 1.5e-6,
            egr: 0.0,
            egr_cooler: 0.0,
            boost_volume: 0.2e-3,
            intake_volume: 0.2e-3,
            exhaust_volume: 0.2e-3,
            tailpipe: 0.4e-3,
        },
        breathing: 0.78,
        tuning: None,
        friction: ChenFlynn::petrol().at_bore(0.068),
        oil: OilGrade::sae_15w40(),
        pump: OilPump::sized(1.8e5, 200.0, 2.5e5),
        reciprocating: 0.25,
        balance_shafts: false,
        inertia: INERTIA,
        leak: 3e-6,
        injection: Injection::common_rail(0.0),
        spark: Spark { knock_control: false, lambda: 0.87, duration: 70.0 * PI / 180.0, ..Spark::typical(25.0) },
        boost: None,
        thermal: Thermal { capacity: 1500.0, coolant: 295.0, oil: 45.0, friction_to_coolant: 0.5 },
        governor: Some(Governor::mechanical(SET, DROOP)),
    })
}

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MowerReading {
    /// Time since it was built, s.
    pub time: f64,
    /// The blade's speed, rpm, and the torque on it, N·m.
    pub blade: (f64, f64),
    /// How far its throttle stands open.
    pub throttle: f64,
    /// Its fins, its oil and the hottest wall, °C.
    pub celsius: [f64; 3],
    /// The air past its fins, L/s, what that leaves them at, °C, and what the fan takes, W.
    pub air: [f64; 3],
    /// How much of the screen grass has covered.
    pub matted: f64,
    /// Its oil's pressure, bar: under half a bar its bearings run dry.
    pub oil: f64,
    /// Its plug, and how many of its sparks failed since the last pull.
    pub plug: Option<Plug>,
    /// See above.
    pub missed: u64,
    /// How hard its piston grips the bore, 0 to 1, and whether its bearings have ever seized.
    pub harm: (f64, bool),
}

/// The mower.
pub struct Mower {
    engine: Engine,
    cooling: AirCooled,
    /// Its crank's angle and speed.
    shaft: (f64, f64),
    /// How thick the grass stands, 0 to 1.
    grass: f64,
    lit: bool,
    /// How much longer its cord comes, s.
    cord: f64,
    /// The sparks that had failed as it was last pulled.
    missed: u64,
    time: f64,
    reading: MowerReading,
}

impl Mower {
    /// Its engine, to read.
    #[must_use]
    pub const fn engine(&self) -> &Engine {
        &self.engine
    }

    /// It standing cold on short grass. `None` if its engine cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut engine = Engine::new(spec()?, 0.4, 101_325.0, SUMMER, SUMMER).ok()?;
        engine.fit_ignition(Source::Magneto { half: MAGNET });
        engine.lighting.iter_mut().flat_map(|l| &mut l.plugs).for_each(|p| p.range = HOT);
        let summer = Kelvin::new(SUMMER)?;
        Some(Self {
            engine,
            cooling: AirCooled::new(AirCooledSpec::single(Watts::new(FINNED)), summer),
            shaft: (0.4, 0.0),
            grass: 0.0,
            lit: false,
            cord: 0.0,
            missed: 0,
            time: 0.0,
            reading: MowerReading::default(),
        })
    }

    /// The last step's reading.
    #[must_use]
    pub const fn reading(&self) -> MowerReading {
        self.reading
    }

    /// Pulls its cord, or lets go its handle, which stops its spark.
    pub fn pull(&mut self) {
        self.lit = !self.lit;
        self.cord = if self.lit { PULL.1 } else { 0.0 };
        self.missed = self.failed();
    }

    /// The sparks that have not jumped.
    fn failed(&self) -> u64 {
        self.engine.lighting.as_ref().map_or(0, |l| l.sparks[0] - l.sparks[1])
    }

    /// Hoses it down, lead and all.
    pub fn soak(&mut self) {
        if let Some(p) = self.engine.lighting.as_mut().and_then(|l| l.plugs.first_mut()) {
            p.wet = 1.0;
        }
    }

    /// Puts a plug in it that has done three hundred hours, or if it has a worn one, a new one; says whether it is the old one.
    pub fn swap_plug(&mut self) -> bool {
        let Some(p) = self.engine.lighting.as_mut().and_then(|l| l.plugs.first_mut()) else { return false };
        let old = p.gap < 0.9e-3 && p.soot < 0.5e-6;
        let (gap, soot) = if old { OLD } else { (0.8e-3, 0.0) };
        *p = Plug { soot, wet: p.wet, range: p.range, ..Plug::new(gap, p.nose) };
        old
    }

    /// Gums up the linkage of its governor's weights, or cleans it; says whether it sticks. A sticky one waits, comes late and too far, and
    /// the engine hunts.
    pub const fn gum(&mut self) -> bool {
        let Some(g) = &mut self.engine.governor else { return false };
        let Some(w) = &mut g.weights else { return false };
        let sticks = w.sticks < GUM;
        w.sticks = if sticks { GUM } else { Flyweights::new().sticks };
        sticks
    }

    /// Whether its handle is held.
    #[must_use]
    pub const fn is_lit(&self) -> bool {
        self.lit
    }

    /// How thick the grass stands, 0 to 1.
    #[must_use]
    pub const fn grass(&self) -> f64 {
        self.grass
    }

    /// Meets grass so thick.
    pub fn meet(&mut self, grass: f64) {
        self.grass = grass.clamp(0.0, 1.0);
    }

    /// Wipes the screen, or if it is clean mats it over at once.
    pub fn screen(&mut self) {
        let matted = &mut self.cooling.faults.screen;
        *matted = if *matted > 0.05 { 0.0 } else { MATS.1 };
    }

    /// Takes the shroud off, or puts it back.
    pub fn shroud(&mut self) {
        self.cooling.faults.shroud = !self.cooling.faults.shroud;
    }

    /// Whether the shroud is on.
    #[must_use]
    pub const fn is_shrouded(&self) -> bool {
        self.cooling.faults.shroud
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let (theta, omega) = self.shaft;
        let i = Inputs {
            t_ambient: SUMMER,
            t_coolant: self.cooling.metal().value(),
            t_oil: self.cooling.oil().value(),
            fuel_on: self.lit,
            ..Inputs::warm(theta, omega, DT, 0.0)
        };
        let out = self.engine.step(&i);
        let density = 101_325.0 / (287.0 * SUMMER);
        let summer = Kelvin::new(SUMMER).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let air = (KilogramsPerCubicMeter::new(density), summer);
        let heat = (Watts::new(out.q_coolant), Watts::new(out.q_oil));
        let fan = self.cooling.step(RadiansPerSecond::new(omega), heat, air, Seconds::new(DT)).value();
        // Air and grass both take a blade's torque as its speed squared.
        let share = omega / SET;
        let blade = (BLADE + THICK * self.grass) * share * share.abs();
        // The cord brings it up to the arm's speed and runs free past that.
        let arm = if self.cord > 0.0 && omega < PULL.0 { INERTIA / (4.0 * DT) } else { 0.0 };
        self.cord -= DT;
        let push = out.torque - fan - blade + arm * PULL.0;
        let mut next = (INERTIA * omega + DT * push) / (INERTIA + DT * (out.damping + arm));
        let still = (omega * next <= 0.0 || next.abs() < 0.05) && next.abs() < 1.0;
        if still && (out.gas + out.inertia + arm * PULL.0).abs() <= out.hold {
            next = 0.0;
        }
        self.shaft = (theta + next * DT, next);
        if omega > 0.5 * SET {
            let (over, most) = MATS;
            let matted = &mut self.cooling.faults.screen;
            *matted = (*matted + self.grass * most / over * DT).min(most);
        }
        self.time += DT;
        let hot = self.engine.walls().fold(0.0, f64::max);
        let celsius = [self.cooling.metal().value(), self.cooling.oil().value(), hot].map(|k| k - 273.15);
        let (flow, leaves) = self.cooling.draught();
        self.reading = MowerReading {
            time: self.time,
            blade: (next * 30.0 / PI, blade),
            throttle: self.engine.rack,
            celsius,
            air: [1e3 * flow.value() / density, leaves.value() - 273.15, fan * omega],
            matted: self.cooling.faults.screen,
            oil: out.oil_pressure / 1e5,
            plug: self.engine.lighting.as_ref().and_then(|l| l.plugs.first().copied()),
            missed: self.failed() - self.missed,
            harm: (self.engine.grip, self.reading.harm.1 || self.engine.bearings.seized()),
        };
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.time + seconds;
        while self.time < end - 0.5 * DT {
            self.step();
        }
    }
}

#[cfg(test)]
mod tests;
