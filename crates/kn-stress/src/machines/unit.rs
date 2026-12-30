//! An engine and its driveline on a stand: MECH-05's 4.5 L diesel on an all-speed governor, optionally through a
//! torque converter, into DT-04's 18F/6R powershift, its output a flywheel against an absorber's torque. Bench 4's
//! tractor is one; scenes M1 and M4 put many on one stand.
//!
//! The box's shift controller is told the torque at its input as an ECU knows it: the engine's brake torque (or the
//! converter's turbine torque) low-passed over 0.1 s, since one 240 Hz sample of a four's gas torque swings with the
//! cylinder in its stroke (`docs/decisions.md` §310).

use core::f64::consts::PI;

use kn_drivetrain::converter::{Converter, ConverterLaw};
use kn_drivetrain::gearbox::Powershift;
use kn_drivetrain::{Driveline, Handle, Shaft};
use kn_engine::engine::{Engine, Inputs, Outputs};
use kn_engine::governor::Governor;
use kn_units::{NewtonMeters, SquareMeters};

use super::specs::four_five;
use super::stand::Stand;
use super::tractor::box_spec;

mod transmission;
use transmission::Transmission;
pub use transmission::TransmissionReading;

/// The torque the controller knows settles over this, s.
const KNOWN: f64 = 0.1;
/// A loader's packs, N·m: half as much again as its converter's stall puts on the last of them (1,500 N·m).
const LOADER_PACKS: f64 = 2250.0;
/// Their pistons: that torque at 12 of the transmission's 14 bar.
const LOADER_PISTON: SquareMeters = SquareMeters::new(0.018);
/// How a driver who creeps works the pedal: the share of the pack he lets up for each rad/s that the output is short, and what of that he adds
/// each second.
const FOOT: [f64; 2] = [0.01, 0.04];
/// The output's speed the absorber gives its whole torque from, rad/s.
const CRAWL: f64 = 0.1;

/// What a unit's engine does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UnitSpec {
    /// The engine's rated speed, rad/s; the governor's no-load speed is 8 % above it, at full hand throttle.
    pub rated: f64,
    /// The governor's droop to full rack, a fraction of its no-load speed.
    pub droop: f64,
    /// Through a torque converter (a loader's) or straight onto the box's shuttle pack (a tractor's).
    pub converter: bool,
    /// Whether that converter has a lock-up clutch.
    pub locks: bool,
    /// Whether its transmission has an oil that it heats.
    pub sump: bool,
    /// The group and range the box starts in, from 0.
    pub gear: (usize, usize),
    /// The absorber's torque at the output, N·m.
    pub load: f64,
}

impl UnitSpec {
    /// Bench 4's tractor: 2,200 rpm rated (2,376 rpm at no load, 7.5 % droop), no converter, group 3, range 2.
    #[must_use]
    pub const fn tractor(load: f64) -> Self {
        Self {
            rated: 2200.0 * PI / 30.0,
            droop: 0.075,
            converter: false,
            locks: false,
            sump: false,
            gear: (2, 1),
            load,
        }
    }

    /// That tractor with its transmission's oil, which its shuttle pack heats as it slips: bench 4's.
    #[must_use]
    pub const fn inching(load: f64) -> Self {
        Self { sump: true, ..Self::tractor(load) }
    }

    /// A wheel loader's driveline: the same engine rated at 2,100 rpm through a 300 mm converter (stall ratio 2.2),
    /// group 2, range 1 (the box standing in for a loader's own powershift; an estimate).
    #[must_use]
    pub const fn loader(load: f64) -> Self {
        Self { rated: 2100.0 * PI / 30.0, droop: 0.075, converter: true, locks: false, sump: false, gear: (1, 0), load }
    }

    /// That loader with its converter's lock-up clutch and its transmission's oil: bench 4's.
    #[must_use]
    pub const fn locking(load: f64) -> Self {
        Self { locks: true, sump: true, ..Self::loader(load) }
    }
}

/// One engine and its driveline on a stand.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Unit {
    engine: Engine,
    crank: Shaft,
    shafts: [Shaft; 4],
    gearbox: Handle<Powershift>,
    converter: Option<Handle<Converter>>,
    transmission: Option<Transmission>,
    load: f64,
    known: f64,
    /// The output's speed its driver creeps at with the inching pedal, rad/s, and the share of the pack that his foot has found.
    creep: Option<f64>,
    foot: f64,
}

/// A converter for this engine: 300 mm in 860 kg/m³ oil, stall ratio 2.2, coupling point 0.85 (DT-02's).
fn law() -> Option<ConverterLaw> {
    ConverterLaw::new(0.3, 860.0, 0.0044, 2.2, 0.85)
}

impl Unit {
    /// A unit on `stand`, turning at about its rated speed. `None` if the engine, the converter or a shaft cannot be
    /// built.
    pub fn new(stand: &mut Stand, spec: UnitSpec) -> Option<Self> {
        let rated = spec.rated;
        let governor = Governor::placed(1.08 * rated, spec.droop, 3.0, 600.0, 6.0);
        let engine = Engine::new(four_five(Some(governor))?, 0.0, 101_325.0, 293.15, 363.15).ok()?;
        let mut bx = box_spec();
        if spec.locks {
            // A converter's stall torque goes through its packs, over twice the engine's.
            bx.capacity = NewtonMeters::new(LOADER_PACKS);
            bx.pack.piston = LOADER_PISTON;
        }
        let (g, r) = (bx.group.get(spec.gear.0).copied()?, bx.range.get(spec.gear.1).copied()?);
        let we = 0.98 * rated;
        let crank = stand.shaft(3.0, we)?;
        let (input, converter) = if spec.converter {
            let turbine = stand.shaft(0.1, 0.9 * we)?;
            let c = Converter::new(&mut stand.line, crank, turbine, law()?);
            (turbine, Some(stand.line.add(c)))
        } else {
            (crank, None)
        };
        let wi = if spec.converter { 0.9 * we } else { we };
        let shafts = [input, stand.shaft(0.1, wi)?, stand.shaft(0.1, wi / g)?, stand.shaft(13.0, wi / (g * r))?];
        let mut gearbox = Powershift::new(&mut stand.line, shafts, bx);
        gearbox.shift_group(spec.gear.0);
        gearbox.set_range(spec.gear.1);
        let gearbox = stand.line.add(gearbox);
        let transmission = if spec.sump {
            let [_, behind, ..] = shafts;
            let turns = if spec.converter { input } else { behind };
            Some(Transmission::new(stand, [crank, turns], (converter.filter(|_| spec.locks), gearbox), rated)?)
        } else {
            None
        };
        let (load, known, creep, foot) = (spec.load, 0.0, None, 0.0);
        Some(Self { engine, crank, shafts, gearbox, converter, transmission, load, known, creep, foot })
    }

    /// The engine.
    #[must_use]
    pub const fn engine(&self) -> &Engine {
        &self.engine
    }

    /// See [`Engine::work_alike`].
    pub fn work_alike(&mut self, alike: bool) {
        self.engine.work_alike(alike);
    }

    /// The box.
    #[must_use]
    pub fn gearbox<'a>(&self, line: &'a Driveline) -> Option<&'a Powershift> {
        line.get(self.gearbox)
    }

    /// The torque its controller knows at the box's input, N·m.
    #[must_use]
    pub const fn known(&self) -> f64 {
        self.known
    }

    /// The crank's and the output's shafts.
    #[must_use]
    pub const fn ends(&self) -> (Shaft, Shaft) {
        let [_, _, _, output] = self.shafts;
        (self.crank, output)
    }

    /// What its transmission shows, if it has an oil.
    #[must_use]
    pub fn transmission(&self, stand: &Stand) -> Option<TransmissionReading> {
        self.transmission.as_ref().map(|t| t.read(stand))
    }

    /// Lets the lock-up clutch work or holds it open, and says which. `None` without one.
    pub fn switch_lock(&mut self) -> Option<bool> {
        self.transmission.as_mut().and_then(Transmission::switch)
    }

    /// Its driver presses the inching pedal so that the output turns at `speed`, rad/s, or lets it up.
    pub const fn creep(&mut self, speed: Option<f64>) {
        (self.creep, self.foot) = (speed, 0.0);
    }

    /// Whether he does.
    #[must_use]
    pub const fn creeps(&self) -> bool {
        self.creep.is_some()
    }

    /// Blocks its transmission oil's cooler or clears it, and says which. `None` without one.
    pub fn block_cooler(&mut self) -> Option<bool> {
        self.transmission.as_mut().map(Transmission::block)
    }

    /// Sets its transmission oil's temperature, °C.
    pub fn warm(&mut self, celsius: f64) {
        if let Some(t) = &mut self.transmission {
            t.warm(celsius);
        }
    }

    /// The absorber's torque at the output, N·m.
    pub fn set_load(&mut self, load: f64) {
        self.load = load.max(0.0);
    }

    /// The absorber's torque at the output, N·m.
    #[must_use]
    pub const fn load(&self) -> f64 {
        self.load
    }

    /// Steps the group by `by` (+1 up, −1 down) under load, inside 1 to 6, unless a step is under way.
    pub fn shift(&mut self, line: &mut Driveline, by: isize) {
        if let Some(b) = line.get_mut(self.gearbox) {
            let to = b.gear()[1].checked_add_signed(by).filter(|&t| t < 6);
            if let Some(to) = to
                && !b.shifting()
            {
                b.shift_group(to);
            }
        }
    }

    /// The engine's step and the drives it puts on the stand for the next world step (the step itself is the
    /// stand's, once for every unit on it).
    pub fn drive(&mut self, stand: &mut Stand, dt: f64) {
        let (crank, output) = self.ends();
        let out = self.fire(stand.motion(crank), dt);
        let rates = [crank, output].map(|s| stand.motion(s).1);
        self.pull(&mut stand.line, rates, &out, dt);
    }

    /// The engine's step alone, its crank at the angle and the rate given.
    pub fn fire(&mut self, (theta, omega): (f64, f64), dt: f64) -> Outputs {
        self.engine.step(&Inputs::warm(theta, omega, dt, 1.0))
    }

    /// Puts what its engine gives, and what its absorber and its box take, on its driveline for the next world step, its crank and its
    /// output turning at the rates given.
    pub fn pull(&mut self, line: &mut Driveline, [omega, turning]: [f64; 2], out: &Outputs, dt: f64) {
        let at_input = match self.converter.and_then(|c| line.get(c)) {
            Some(c) => {
                let locked = self.transmission.as_ref().map_or(0.0, |t| t.carried(line));
                c.turbine_torque().value().abs() + locked
            }
            None => out.torque - out.damping * omega,
        };
        if at_input.is_finite() {
            self.known += (at_input - self.known) * dt / KNOWN;
        }
        line.apply(self.crank, out.torque, out.damping);
        let [_, _, _, output] = self.shafts;
        // The absorber holds back what turns and never turns it: at a crawl its torque goes as the speed.
        if turning.abs() < CRAWL {
            line.apply(output, 0.0, self.load / CRAWL);
        } else {
            line.apply(output, -self.load * turning.signum(), 0.0);
        }
        if let Some(t) = &mut self.transmission {
            t.drive(line, omega, dt);
        }
        if let Some(b) = line.get_mut(self.gearbox) {
            b.set_input_torque(NewtonMeters::new(self.known));
            let share = self.creep.map_or(1.0, |want| {
                let short = want - turning;
                self.foot = (self.foot + FOOT[1] * short * dt).clamp(0.0, 1.0);
                self.foot + FOOT[0] * short
            });
            b.set_inching(share);
        }
    }
}
