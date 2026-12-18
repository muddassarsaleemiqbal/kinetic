//! Bench 4's PTO station (DT-07 with a real engine, plan 1.19): MECH-05's 4.5 L diesel on its governor drives a
//! tractor's independent 540 rpm PTO into a baler. `kn-couple-machines`' DT-07 case (`src/tests/pto.rs`) checks the
//! same driveline behind a droop line; here the engine is the cycle-resolved one, as plan 1.19's T1 and T6 re-runs ask.
//!
//! The driveline is DT-07's: crank (3 kg·m², **estimate**) → the PTO's wet clutch (eight faces, 900 N·m) and its
//! 2,000:540 gear, with its brake (six faces, 1,000 N·m) → stub (0.05 kg·m²) → a shear bolt (one M8 class 8.8 in
//! double shear, rated 1,500 N·m) → the implement's shaft (0.05 kg·m²) → an overrunning clutch → the baler's rotor
//! (40 kg·m², its drag 2 N·m·s/rad, **estimates**). A jam is a brake on the rotor that grips at once. The governor's
//! no-load speed is DT-07's, 8 % over 2,000 rpm, on a 7.5 % droop, so the light rotor runs at about 583 rpm. Set
//! lower, to run it at 540, the soft start's lock-up shears the bolt now and then: the clutch has ramped to about
//! 1,290 N·m at the stub when it locks, and the engine's firing pulses add up to 210 N·m more there (decision §395). The clutch's pressure is ramped toward its 900 N·m over 12 s (DT-07's soft start, an **estimate**).

use core::f64::consts::PI;

use kn_drivetrain::clutch::{Clutch, ClutchSpec, Freewheel, ShearBolt, Stribeck, WetSpec};
use kn_drivetrain::pto::TractorPto;
use kn_drivetrain::{Handle, Shaft};
use kn_engine::engine::{Engine, Inputs};
use kn_engine::governor::Governor;
use kn_units::{KilogramMetersSquared, Meters, NewtonMeters, Newtons, PascalSeconds, Pascals, Seconds, SquareMeters};

use super::specs::four_five;
use super::stand::Stand;

const DT: f64 = 1.0 / 240.0;
/// The engine speed that turns the PTO at 540 rpm, rad/s.
pub const AT_540: f64 = 2000.0 * PI / 30.0;
/// The governor's no-load speed over 2,000 rpm (DT-07's droop line).
pub const NO_LOAD: f64 = 1.08;
/// The PTO's gear, engine over stub.
const RATIO: f64 = 2000.0 / 540.0;
/// The soft start's ramp, s.
const SOFT: f64 = 12.0;
/// The rotor's inertia, kg·m², and its drag, N·m·s/rad (DT-07's, **estimates**).
const ROTOR: (f64, f64) = (40.0, 2.0);
/// The engine torque filter's time constant, s.
const SMOOTH: f64 = 0.25;
/// The jam's grip once applied, N (on a 0.2–0.3 m disc of friction 0.5: far past the bolt).
const JAM: f64 = 1e6;

/// A wet pack of `faces` (DT-07's).
fn pack(faces: f64) -> WetSpec {
    WetSpec {
        plates: ClutchSpec {
            faces,
            outer: Meters::new(0.1),
            inner: Meters::new(0.07),
            friction: Stribeck::flat(0.12),
            runaway: KilogramMetersSquared::new(0.0),
        },
        piston: SquareMeters::new(0.01),
        spring: Newtons::new(500.0),
        oil: PascalSeconds::new(0.02),
        gap: Meters::new(1.5e-4),
    }
}

/// What the station shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PtoReading {
    /// Time, s.
    pub time: f64,
    /// The engine's speed, rpm.
    pub engine_rpm: f64,
    /// The engine's brake torque, N·m, smoothed over its firing pulses (a 0.25 s first-order filter).
    pub engine_torque: f64,
    /// The PTO stub's speed, rpm.
    pub stub_rpm: f64,
    /// The baler rotor's speed, rpm.
    pub rotor_rpm: f64,
    /// Whether the PTO is engaged.
    pub engaged: bool,
    /// Whether the PTO's clutch is locked.
    pub locked: bool,
    /// The shear bolt's peak torque, N·m.
    pub bolt_peak: f64,
    /// Whether the shear bolt has sheared.
    pub sheared: bool,
    /// Whether the rotor is jammed.
    pub jammed: bool,
    /// Whether the overrunning clutch is carrying the drive.
    pub driving: bool,
}

/// The PTO station.
pub struct PtoRig {
    stand: Stand,
    engine: Engine,
    crank: Shaft,
    stub: Shaft,
    rotor: Shaft,
    pto: Handle<TractorPto>,
    bolt: Handle<ShearBolt>,
    free: Handle<Freewheel>,
    jam: Handle<Clutch>,
    jammed: bool,
    time: f64,
    torque: f64,
    reading: PtoReading,
}

impl PtoRig {
    /// The station, the engine at its governed speed and the PTO off. `None` if a part cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        Self::set(NO_LOAD)
    }

    /// The station with the governor's no-load speed at `over` × 2,000 rpm.
    #[must_use]
    pub fn set(over: f64) -> Option<Self> {
        let mut stand = Stand::new(DT)?;
        let governor = Governor::placed(over * AT_540, 0.075, 3.0, 600.0, 6.0);
        let engine = Engine::new(four_five(Some(governor))?, 0.0, 101_325.0, 293.15, 363.15).ok()?;
        let crank = stand.shaft(3.0, 1.05 * AT_540)?;
        let (stub, line, rotor) = (stand.shaft(0.05, 0.0)?, stand.shaft(0.05, 0.0)?, stand.shaft(ROTOR.0, 0.0)?);
        let pto = TractorPto::new(
            &mut stand.line,
            (crank, stub),
            RATIO,
            (pack(8.0), NewtonMeters::new(900.0)),
            (pack(6.0), NewtonMeters::new(1000.0)),
            Seconds::new(SOFT),
        );
        let pto = stand.line.add(pto);
        // One M8 class 8.8 bolt in double shear: `A_s` = 36.6 mm² (ISO 898-1), `τ_u = α_v R_m` = 0.6 × 800 MPa
        // (EN 1993-1-8 Table 3.4), at the radius that rates it 1,500 N·m.
        let (area, shear) = (36.6e-6, 0.6 * 800e6);
        let radius = 1500.0 / (2.0 * shear * area);
        let bolt = ShearBolt::new(
            &mut stand.line,
            (stub, line),
            2.0,
            Pascals::new(shear),
            SquareMeters::new(area),
            Meters::new(radius),
        );
        let bolt = stand.line.add(bolt);
        let free = Freewheel::new(&mut stand.line, line, Some(rotor));
        let free = stand.line.add(free);
        let spec = ClutchSpec {
            faces: 2.0,
            outer: Meters::new(0.3),
            inner: Meters::new(0.2),
            friction: Stribeck::flat(0.5),
            runaway: KilogramMetersSquared::new(0.0),
        };
        let jam = Clutch::new(&mut stand.line, rotor, None, spec);
        let jam = stand.line.add(jam);
        let reading = PtoReading::default();
        Some(Self {
            stand,
            engine,
            crank,
            stub,
            rotor,
            pto,
            bolt,
            free,
            jam,
            jammed: false,
            time: 0.0,
            torque: 0.0,
            reading,
        })
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> PtoReading {
        self.reading
    }

    /// Engages the PTO (its soft start) or, engaged, disengages it (its brake).
    pub fn toggle(&mut self) {
        if let Some(p) = self.stand.line.get_mut(self.pto) {
            if p.engaged() {
                p.disengage();
            } else {
                p.engage();
            }
        }
    }

    /// Jams the rotor, or frees it.
    pub fn jam(&mut self) {
        self.jammed = !self.jammed;
        if let Some(j) = self.stand.line.get_mut(self.jam) {
            j.set_clamp(Newtons::new(if self.jammed { JAM } else { 0.0 }));
        }
    }

    /// One 240 Hz step: the engine's, the rotor's drag, the stand's.
    pub fn step(&mut self) {
        let (theta, omega) = self.stand.motion(self.crank);
        let out = self.engine.step(&Inputs::warm(theta, omega, DT, 1.0));
        self.stand.line.apply(self.crank, out.torque, out.damping);
        self.stand.line.apply(self.rotor, 0.0, ROTOR.1);
        self.stand.step();
        self.time += DT;
        self.torque += (out.torque - out.damping * omega - self.torque) * DT / SMOOTH;
        let rpm = |s: Shaft| self.stand.motion(s).1 * 30.0 / PI;
        let pto = self.stand.line.get(self.pto);
        let bolt = self.stand.line.get(self.bolt);
        self.reading = PtoReading {
            time: self.time,
            engine_rpm: rpm(self.crank),
            engine_torque: self.torque,
            stub_rpm: rpm(self.stub),
            rotor_rpm: rpm(self.rotor),
            engaged: pto.is_some_and(TractorPto::engaged),
            locked: pto.is_some_and(|p| p.clutch().plates().sticking()),
            bolt_peak: bolt.map_or(0.0, |b| b.peak().value()),
            sheared: bolt.is_some_and(ShearBolt::sheared),
            jammed: self.jammed,
            driving: self.stand.line.get(self.free).is_some_and(Freewheel::locked),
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
