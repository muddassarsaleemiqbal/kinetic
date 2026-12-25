//! Bench 4's powershift on an inertia dyno (`machines.md` §6.2; DT-04 with a real engine): MECH-05's 4.5 L diesel on
//! an all-speed governor drives `kn-couple-machines`' DT-04 18F/6R powershift on a stand; its output turns a 13 kg·m²
//! inertia against a dyno's absorbing torque, the tractor's drawbar load at the box's output (`docs/decisions.md`
//! §211's estimates). A group step under load is the box's own clutch-to-clutch shift (§208), the engine's torque fed
//! to its controller each step ([`super::unit`]). The left of its two final drives stands on the output with its own oil ([`FinalReading`]). On ground through tyres it waits for plan 1.14.

use core::f64::consts::PI;

use kn_drivetrain::clutch::{ClutchSpec, Stribeck, WetSpec};
use kn_drivetrain::gearbox::{Powershift, PowershiftSpec};
use kn_units::{KilogramMetersSquared, Meters, NewtonMeters, Newtons, PascalSeconds, Seconds, SquareMeters};

use super::stand::Stand;
mod finals;

pub use finals::FinalReading;

use finals::FinalDrive;

use super::unit::{TransmissionReading, Unit, UnitSpec};

const DT: f64 = 1.0 / 240.0;
/// MECH-05's rated speed, rad/s.
pub const RATED: f64 = 2200.0 * PI / 30.0;

/// How long its shuttle pack takes to come up, s: an electronic shuttle's modulated launch of a second or two (estimate).
const ENGAGES: f64 = 2.0;
/// The output's speed for each m/s over the ground: 0.9 m wheels behind 25:1.
pub const GEARED: f64 = 25.0 / 0.9;
/// The creep of `machines-drivetrain.md` §4.4, 0.2 km/h, m/s.
pub const CREEP: f64 = 0.2 / 3.6;

/// DT-04's 18F/6R box (`kn-couple-machines/src/tests/gearbox.rs`; estimates of the class, §211).
#[must_use]
pub fn box_spec() -> PowershiftSpec {
    PowershiftSpec {
        shuttle: [1.0, -1.1],
        group: vec![2.0, 1.74, 1.51, 1.31, 1.14, 1.0],
        range: vec![4.0, 2.4, 1.44],
        pack: WetSpec {
            plates: ClutchSpec {
                faces: 10.0,
                outer: Meters::new(0.1),
                inner: Meters::new(0.075),
                friction: Stribeck::flat(0.12),
                runaway: KilogramMetersSquared::new(0.0),
            },
            piston: SquareMeters::new(0.012),
            spring: Newtons::new(600.0),
            oil: PascalSeconds::new(0.01),
            gap: Meters::new(5e-4),
        },
        capacity: NewtonMeters::new(1500.0),
        torque_phase: Seconds::new(0.15),
        inertia_phase: Seconds::new(0.15),
        margin: 1.3,
        release: 1.0,
        mesh: 0.985,
        engage: Seconds::new(ENGAGES),
    }
}

/// What the dyno shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TractorReading {
    /// Time, s.
    pub time: f64,
    /// The engine's speed, rpm.
    pub engine_rpm: f64,
    /// The output's speed, rpm.
    pub output_rpm: f64,
    /// The engine's brake torque as its ECU knows it (over the last 0.1 s), N·m.
    pub engine_torque: f64,
    /// The box's output torque, N·m.
    pub output_torque: f64,
    /// The group engaged, from 1.
    pub group: usize,
    /// The range engaged, from 1.
    pub range: usize,
    /// Whether a group step is under way.
    pub shifting: bool,
    /// The box's ratio.
    pub ratio: f64,
    /// The engine's boost, bar gauge.
    pub boost: f64,
    /// The engine's rack, 0 to 1.
    pub rack: f64,
    /// How far the shuttle pack is taken up, 0 to 1.
    pub taken: f64,
    /// The transmission: its oil, and the loader's converter.
    pub transmission: Option<TransmissionReading>,
    /// Its left final drive.
    pub finals: FinalReading,
}

/// The powershift dyno.
pub struct Tractor {
    stand: Stand,
    unit: Unit,
    finals: FinalDrive,
    time: f64,
    reading: TractorReading,
}

impl Tractor {
    /// The dyno in group 3, range 2 (3.62:1), the engine near rated, the absorber taking `load` N·m at the output.
    /// `None` if the engine or the stand cannot be built.
    #[must_use]
    pub fn new(load: f64) -> Option<Self> {
        Self::on(UnitSpec::inching(load))
    }

    /// The dyno with a wheel loader's driveline on it: the engine through a converter that locks up into the box in
    /// group 2, range 1 (6.96:1). `None` as for the tractor.
    #[must_use]
    pub fn loader(load: f64) -> Option<Self> {
        Self::on(UnitSpec::locking(load))
    }

    fn on(spec: UnitSpec) -> Option<Self> {
        let mut stand = Stand::new(DT)?;
        let unit = Unit::new(&mut stand, spec)?;
        let (_, output) = unit.ends();
        let finals = FinalDrive::new(&mut stand, output)?;
        Some(Self { stand, unit, finals, time: 0.0, reading: TractorReading::default() })
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// Its engine, to read.
    #[must_use]
    pub const fn engine(&self) -> &kn_engine::engine::Engine {
        self.unit.engine()
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> TractorReading {
        self.reading
    }

    /// The absorber's torque at the output, N·m.
    pub fn set_load(&mut self, load: f64) {
        self.unit.set_load(load);
    }

    /// Steps the group by `by` (+1 up, −1 down) under load, inside 1 to 6.
    pub fn shift(&mut self, by: isize) {
        self.unit.shift(&mut self.stand.line, by);
    }

    /// Lets the loader's lock-up clutch work or holds it open, and says which. `None` on the tractor.
    pub fn switch_lock(&mut self) -> Option<bool> {
        self.unit.switch_lock()
    }

    /// The tractor's driver presses the inching pedal to creep at `speed`, m/s over the ground, or lets it up.
    pub fn creep(&mut self, speed: Option<f64>) {
        self.unit.creep(speed.map(|v| v * GEARED));
    }

    /// Whether he does.
    #[must_use]
    pub const fn creeps(&self) -> bool {
        self.unit.creeps()
    }

    /// Blocks the transmission's oil cooler or clears it, and says which. `None` without one.
    pub fn block_cooler(&mut self) -> Option<bool> {
        self.unit.block_cooler()
    }

    /// Sets the transmission oil's temperature, °C.
    pub fn warm(&mut self, celsius: f64) {
        self.unit.warm(celsius);
    }

    /// Tears its left final drive's axle seal, or fits a new one; and says whether it is torn.
    pub fn tear_seal(&mut self) -> bool {
        self.finals.tear(&mut self.stand)
    }

    /// Lets the oil out of its left final drive by its drain plug, or puts it right; and says whether the plug is out.
    pub fn unplug(&mut self) -> bool {
        self.finals.unplug(&mut self.stand)
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        self.finals.settle(&mut self.stand, self.reading.output_torque);
        self.unit.drive(&mut self.stand, DT);
        self.stand.step();
        self.time += DT;
        let (crank, output) = self.unit.ends();
        let (_, w_out) = self.stand.motion(output);
        let (_, w_eng) = self.stand.motion(crank);
        self.finals.step(&mut self.stand, w_out, DT);
        let b = self.unit.gearbox(&self.stand.line);
        let [_, g, r] = b.map_or([0, 0, 0], Powershift::gear);
        let engine = self.unit.engine();
        self.reading = TractorReading {
            time: self.time,
            engine_rpm: w_eng * 30.0 / PI,
            output_rpm: w_out * 30.0 / PI,
            engine_torque: self.unit.known(),
            output_torque: b.map_or(0.0, |b| b.output_torque().value()),
            group: g + 1,
            range: r + 1,
            shifting: b.is_some_and(Powershift::shifting),
            ratio: b.map_or(0.0, Powershift::ratio),
            boost: (engine.air.p_boost - 101_325.0) / 1e5,
            rack: engine.rack,
            taken: b.map_or(0.0, Powershift::taken),
            transmission: self.unit.transmission(&self.stand),
            finals: self.finals.reading(&self.stand),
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
