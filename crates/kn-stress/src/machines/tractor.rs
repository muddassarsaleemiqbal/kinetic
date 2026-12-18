//! Bench 4's powershift on an inertia dyno (`machines.md` §6.2; DT-04 with a real engine): MECH-05's 4.5 L diesel on
//! an all-speed governor drives `kn-couple-machines`' DT-04 18F/6R powershift on a stand; its output turns a 13 kg·m²
//! inertia against a dyno's absorbing torque, the tractor's drawbar load at the box's output (`docs/decisions.md`
//! §211's estimates). A group step under load is the box's own clutch-to-clutch shift (§208), the engine's torque fed
//! to its controller each step. On ground through tyres it waits for plan 1.14.

use core::f64::consts::PI;

use kn_drivetrain::Shaft;
use kn_drivetrain::clutch::{ClutchSpec, Stribeck, WetSpec};
use kn_drivetrain::gearbox::{Powershift, PowershiftSpec};
use kn_engine::engine::{Engine, Inputs};
use kn_engine::governor::Governor;
use kn_units::{KilogramMetersSquared, Meters, NewtonMeters, Newtons, PascalSeconds, Seconds, SquareMeters};

use super::specs::four_five;
use super::stand::Stand;

const DT: f64 = 1.0 / 240.0;
/// MECH-05's rated speed, rad/s.
pub const RATED: f64 = 2200.0 * PI / 30.0;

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
}

/// The powershift dyno.
pub struct Tractor {
    stand: Stand,
    engine: Engine,
    shafts: [Shaft; 4],
    gearbox: kn_drivetrain::Handle<Powershift>,
    load: f64,
    /// The engine's brake torque as its ECU knows it: the step's torque over the last 0.1 s (a cycle at rated is 55 ms;
    /// one step's gas torque swings with the cylinder in its stroke).
    known: f64,
    time: f64,
    reading: TractorReading,
}

impl Tractor {
    /// The dyno in group 3, range 2 (3.62:1), the engine near rated, the absorber taking `load` N·m at the output.
    /// `None` if the engine or the stand cannot be built.
    #[must_use]
    pub fn new(load: f64) -> Option<Self> {
        // An all-speed governor at full hand throttle: 2,376 rpm at no load, 7.5 % droop to full rack.
        let governor = Governor::placed(1.08 * RATED, 0.075, 3.0, 600.0, 6.0);
        let engine = Engine::new(four_five(Some(governor))?, 0.0, 101_325.0, 293.15, 363.15).ok()?;
        let spec = box_spec();
        let (g, r) = (spec.group.get(2).copied()?, spec.range.get(1).copied()?);
        let we = 0.98 * RATED;
        let mut stand = Stand::new(DT)?;
        let shafts =
            [stand.shaft(3.0, we)?, stand.shaft(0.1, we)?, stand.shaft(0.1, we / g)?, stand.shaft(13.0, we / (g * r))?];
        let mut gearbox = Powershift::new(&mut stand.line, shafts, spec);
        gearbox.shift_group(2);
        gearbox.set_range(1);
        let gearbox = stand.line.add(gearbox);
        Some(Self { stand, engine, shafts, gearbox, load, known: 0.0, time: 0.0, reading: TractorReading::default() })
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> TractorReading {
        self.reading
    }

    /// The absorber's torque at the output, N·m.
    pub fn set_load(&mut self, load: f64) {
        self.load = load.max(0.0);
    }

    /// Steps the group by `by` (+1 up, −1 down) under load, inside 1 to 6.
    pub fn shift(&mut self, by: isize) {
        if let Some(b) = self.stand.line.get_mut(self.gearbox) {
            let g = b.gear()[1];
            let to = g.checked_add_signed(by).filter(|&t| t < 6);
            if let Some(to) = to
                && !b.shifting()
            {
                b.shift_group(to);
            }
        }
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let [engine, _, _, output] = self.shafts;
        let (theta, omega) = self.stand.motion(engine);
        let out = self.engine.step(&Inputs::warm(theta, omega, DT, 1.0));
        let brake = out.torque - out.damping * omega;
        if brake.is_finite() {
            self.known += (brake - self.known) * DT / 0.1;
        }
        self.stand.line.apply(engine, out.torque, out.damping);
        self.stand.line.apply(output, -self.load, 0.0);
        if let Some(b) = self.stand.line.get_mut(self.gearbox) {
            b.set_input_torque(NewtonMeters::new(self.known));
        }
        self.stand.step();
        self.time += DT;
        let (_, w_out) = self.stand.motion(output);
        let (_, w_eng) = self.stand.motion(engine);
        let b = self.stand.line.get(self.gearbox);
        let [_, g, r] = b.map_or([0, 0, 0], Powershift::gear);
        self.reading = TractorReading {
            time: self.time,
            engine_rpm: w_eng * 30.0 / PI,
            output_rpm: w_out * 30.0 / PI,
            engine_torque: self.known,
            output_torque: b.map_or(0.0, |b| b.output_torque().value()),
            group: g + 1,
            range: r + 1,
            shifting: b.is_some_and(Powershift::shifting),
            ratio: b.map_or(0.0, Powershift::ratio),
            boost: (self.engine.air.p_boost - 101_325.0) / 1e5,
            rack: self.engine.rack,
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
