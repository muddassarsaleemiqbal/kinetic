//! Scenes M1 and M4 on stands: engines and their drivelines (`unit`) on one stand, taking staggered load steps; in M4
//! the tractors also step their powershifts under load and the loaders run through converters.

use std::time::Instant;

use kn_physics::Notebook;
use rayon::prelude::*;

use super::Split;
use crate::machines::stand::{Bay, Stand};
use crate::machines::unit::{Unit, UnitSpec};
use crate::save::part;

const DT: f64 = 1.0 / 240.0;
/// The engine torque a unit's load is a share of, N·m (about full load for this engine near rated).
const FULL: f64 = 450.0;
/// The tractor's ratio in group 3, range 2, and the loader's in group 2, range 1 (DT-04's box).
const TRACTOR_RATIO: f64 = 1.51 * 2.4;
const LOADER_RATIO: f64 = 1.74 * 4.0;
/// Every unit steps its load this often, s, staggered across the units by up to a second.
const PERIOD: f64 = 2.0;

/// The engines worth a thread's while: a step of one is some 40,000 instructions.
const ENGINES: usize = 4;

/// What a fleet holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mix {
    /// M1: engines into powershifts and flywheels, load steps only.
    Engines,
    /// M4: half tractors stepping their groups under load, half loaders through converters.
    Machines,
}

/// A fleet's state for the tests and the lab.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FleetReading {
    /// Time, s.
    pub time: f64,
    /// The slowest and the fastest crank, rpm.
    pub rpm: (f64, f64),
    /// Group steps begun under load.
    pub shifts: u32,
    /// Whether every crank and output turns at a finite rate.
    pub finite: bool,
}

/// Engines and drivelines on one stand.
pub struct Fleet {
    stand: Stand,
    /// Each with the driveline it stands on.
    units: Vec<(Unit, Bay)>,
    mix: Mix,
    /// Each unit's load step's phase in the period, s.
    phases: Vec<f64>,
    time: f64,
    shifts: u32,
    reading: FleetReading,
}

/// `k` of `n` as a fraction, for staggering.
fn share(k: usize, n: usize) -> f64 {
    let at = |x: usize| f64::from(u32::try_from(x).unwrap_or(u32::MAX));
    at(k) / at(n.max(1))
}

impl Fleet {
    /// `count` units of `mix` on one stand. `None` if a unit cannot be built.
    #[must_use]
    pub fn new(mix: Mix, count: usize) -> Option<Self> {
        let mut stand = Stand::new(DT)?;
        // Each engine with its driveline by itself, solved whole (decision §1461).
        stand.world.set_machine_solver(true);
        let mut units = Vec::with_capacity(count);
        for k in 0..count {
            let spec = match mix {
                Mix::Machines if k % 2 == 1 => UnitSpec::loader(0.3 * FULL * LOADER_RATIO),
                _ => UnitSpec::tractor(0.3 * FULL * TRACTOR_RATIO),
            };
            units.push((Unit::new(&mut stand, spec)?, stand.apart()?));
        }
        let phases = (0..count).map(|k| share(k, count)).collect();
        Some(Self { stand, units, mix, phases, time: 0.0, shifts: 0, reading: FleetReading::default() })
    }

    /// How fast each unit's crank turns, rad/s, for drawing.
    pub fn cranks(&self) -> impl Iterator<Item = f64> {
        self.units.iter().map(|(unit, bay)| bay.motion(unit.ends().0).1)
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> FleetReading {
        self.reading
    }

    /// The scheduled load steps and shifts due this step.
    fn events(&mut self) {
        let (t0, t1) = (self.time, self.time + DT);
        let crossed = |at: f64| {
            let k = libm::floor((t1 - at) / PERIOD);
            k >= 0.0 && t0 - at < k * PERIOD
        };
        for (k, ((unit, bay), &phase)) in self.units.iter_mut().zip(&self.phases).enumerate() {
            let tractor = !(self.mix == Mix::Machines && k % 2 == 1);
            let ratio = if tractor { TRACTOR_RATIO } else { LOADER_RATIO };
            let at = 1.0 + phase;
            if crossed(at) {
                let heavy = unit.load() < 0.5 * FULL * ratio;
                unit.set_load(if heavy { 0.8 } else { 0.3 } * FULL * ratio);
            }
            // M4's tractors step up half a period after a load step, and down again a period later.
            if self.mix == Mix::Machines && tractor && crossed(at + 0.5 * PERIOD) {
                let up = unit.gearbox(&bay.line).is_some_and(|b| matches!(b.gear(), [_, 2, _]));
                unit.shift(&mut bay.line, if up { 1 } else { -1 });
                self.shifts += 1;
            }
        }
    }

    /// One 240 Hz step; the engines' share of its time and its whole, s.
    pub fn step(&mut self) -> (f64, f64) {
        let start = Instant::now();
        self.events();
        // Each engine burns and each driveline's parts work by themselves; what they give goes in the world in their order.
        self.units.par_iter_mut().with_min_len(ENGINES).for_each(|(unit, bay)| {
            let (crank, output) = unit.ends();
            let out = unit.fire(bay.motion(crank), DT);
            let rates = [crank, output].map(|s| bay.motion(s).1);
            unit.pull(&mut bay.line, rates, &out, DT);
            bay.solve(DT);
        });
        let driven = Instant::now();
        let world = &mut self.stand.world;
        let seen = &*world;
        let put = |(_, bay): &mut (Unit, Bay)| {
            let mut notes = Notebook::new(seen);
            bay.put(&mut notes);
            notes.close()
        };
        let notes = self.units.par_iter_mut().with_min_len(ENGINES).map(put).collect();
        world.take_all(notes);
        world.step();
        self.units.par_iter_mut().with_min_len(ENGINES).for_each(|(_, bay)| bay.after(world));
        self.time += DT;
        let end = Instant::now();
        let mut r = FleetReading { time: self.time, rpm: (f64::INFINITY, 0.0), shifts: self.shifts, finite: true };
        for (unit, bay) in &self.units {
            let (crank, output) = unit.ends();
            let (w, o) = (bay.motion(crank).1, bay.motion(output).1);
            r.finite &= w.is_finite() && o.is_finite();
            let rpm = w * 30.0 / core::f64::consts::PI;
            r.rpm = (r.rpm.0.min(rpm), r.rpm.1.max(rpm));
        }
        self.reading = r;
        (driven.duration_since(start).as_secs_f64(), end.duration_since(start).as_secs_f64())
    }

    /// One 60 fps frame: four steps, timed.
    pub fn frame(&mut self) -> Split {
        let mut split = Split::default();
        for _ in 0..4 {
            let (machines, total) = self.step();
            split.machines += machines * 1e3;
            split.total += total * 1e3;
        }
        split
    }

    /// Its save: its stand's, its units and where it is in its schedule.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let units: Vec<_> = self.units.iter().map(|(u, b)| Ok((u, b.save()?))).collect::<Result<_, String>>()?;
        part::write(&(self.stand.save()?, units, (self.time, self.shifts), self.reading), "the fleet")
    }

    /// Reads [`Self::save`]'s bytes back into a fleet of the same mix and size.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save; what was read before the error is then kept, and it is not to be stepped.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (stand, units, at, reading): (Vec<u8>, Vec<(Unit, Vec<u8>)>, _, _) = part::read(bytes, "the fleet")?;
        self.stand.load(&stand)?;
        for ((unit, bay), (was, line)) in self.units.iter_mut().zip(units) {
            *unit = was;
            bay.load(&line)?;
        }
        ((self.time, self.shifts), self.reading) = (at, reading);
        Ok(())
    }
}
