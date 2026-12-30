//! Scenes M1 and M4 on stands: engines and their drivelines (`unit`) on one stand, taking staggered load steps; in M4
//! the tractors also step their powershifts under load and the loaders run through converters.
//!
//! The engines are in rows, and an engineer walks up and down the middle one. One within [`NEAR`] of them is stepped 240 times a
//! second; the others once a frame, each on its own tick of the four ([`kn_physics::World::set_pace`], `docs/design/lod.md` §2, tier 1), so that each still
//! turns in every frame drawn, with one cylinder's cycle worked out for all of its cylinders ([`kn_engine::engine::Engine::work_alike`]).

use std::time::Instant;

use kn_engine::engine::Books;
use kn_physics::Notebook;
use rayon::prelude::*;

use super::Split;
use crate::lod::Tiers;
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

/// From one engine to the next, m, and how fast the engineer walks between them, m/s.
const PITCH: f64 = 4.0;
const WALK: f64 = 1.4;
/// An engine the engineer comes this near to is stepped on every tick, m, until they are farther than the second number.
const NEAR: (f64, f64) = (12.0, 15.0);
/// How many ticks a far one's step takes: a frame's.
const FAR: u32 = 4;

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

/// An engine with the driveline it stands on.
struct Own {
    unit: Unit,
    bay: Bay,
    /// Whether the engineer is near.
    near: bool,
    /// How many of the world's steps the one under way stands for, for it: 0 where it sits it out.
    due: u32,
}

/// An engine's save: itself, its driveline, and whether the engineer is near.
type Kept = (Unit, Vec<u8>, bool);

impl Own {
    /// Its engine burns and its driveline's parts work for the step due, if one is.
    fn work(&mut self) {
        if self.due == 0 {
            return;
        }
        let (h, bay) = (f64::from(self.due) * DT, &mut self.bay);
        let (crank, output) = self.unit.ends();
        let out = self.unit.fire(bay.motion(crank), h);
        let rates = [crank, output].map(|s| bay.motion(s).1);
        self.unit.pull(&mut bay.line, rates, &out, h);
        bay.solve(h);
    }
}

/// Engines and drivelines on one stand.
pub struct Fleet {
    stand: Stand,
    units: Vec<Own>,
    tiers: Tiers,
    /// Whether the engineer has left.
    home: bool,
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
    /// `count` units of `mix` on one stand, simplified as `tiers` has it. `None` if a unit cannot be built.
    #[must_use]
    pub fn new(mix: Mix, count: usize, tiers: Tiers) -> Option<Self> {
        let mut stand = Stand::new(DT)?;
        // Each engine with its driveline by itself, solved whole (decision §1461).
        stand.world.set_machine_solver(true);
        let mut units = Vec::with_capacity(count);
        for k in 0..count {
            let spec = match mix {
                Mix::Machines if k % 2 == 1 => UnitSpec::loader(0.3 * FULL * LOADER_RATIO),
                _ => UnitSpec::tractor(0.3 * FULL * TRACTOR_RATIO),
            };
            units.push(Own { unit: Unit::new(&mut stand, spec)?, bay: stand.apart()?, near: true, due: 1 });
        }
        let phases = (0..count).map(|k| share(k, count)).collect();
        let reading = FleetReading::default();
        Some(Self { stand, units, tiers, home: false, mix, phases, time: 0.0, shifts: 0, reading })
    }

    /// How fast each unit's crank turns, rad/s, for drawing.
    pub fn cranks(&self) -> impl Iterator<Item = f64> {
        self.units.iter().map(|o| o.bay.motion(o.unit.ends().0).1)
    }

    /// Each engine's books.
    pub fn books(&self) -> impl Iterator<Item = &Books> {
        self.units.iter().map(|o| &o.unit.engine().books)
    }

    /// The engineer goes home: every engine is far from now on.
    pub fn leave(&mut self) {
        self.home = true;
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
        for (k, (Own { unit, bay, .. }, &phase)) in self.units.iter_mut().zip(&self.phases).enumerate() {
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

    /// Which engines the engineer is near now, and which are stepped.
    fn walk(&mut self) {
        let side = libm::ceil(libm::sqrt(share(self.units.len(), 1)));
        let (long, middle) = (side * PITCH, 0.5 * side * PITCH);
        let gone = libm::fmod(WALK * self.time, 2.0 * long);
        let along = gone.min(2.0 * long - gone);
        let world = &mut self.stand.world;
        for (k, own) in self.units.iter_mut().enumerate() {
            let row = libm::floor(share(k, 1) / side);
            let (x, z) = ((share(k, 1) - row * side) * PITCH - along, row * PITCH - middle);
            let reach = if own.near { NEAR.1 } else { NEAR.0 };
            let near = self.tiers == Tiers::Whole || !self.home && x * x + z * z < reach * reach;
            if near != own.near {
                own.near = near;
                own.bay.pace(world, if near { 1 } else { FAR }, u32::try_from(k).unwrap_or(0));
                own.unit.work_alike(!near);
            }
            own.due = own.bay.due(world);
        }
    }

    /// One 240 Hz step; the engines' share of its time and its whole, s.
    pub fn step(&mut self) -> (f64, f64) {
        let start = Instant::now();
        self.events();
        self.walk();
        // Each engine burns and each driveline's parts work by themselves; what they give goes in the world in their order.
        self.units.par_iter_mut().with_min_len(ENGINES).for_each(Own::work);
        let driven = Instant::now();
        let world = &mut self.stand.world;
        for due in 1..=FAR {
            let units = &mut self.units;
            if units.iter().any(|o| o.due == due) {
                world.over(due, |world| {
                    let seen = &*world;
                    let put = |own: &mut Own| {
                        let mut notes = Notebook::new(seen);
                        own.bay.put(&mut notes);
                        notes.close()
                    };
                    let on = units.par_iter_mut().with_min_len(ENGINES).filter(|o| o.due == due);
                    let notes = on.map(put).collect();
                    world.take_all(notes);
                });
            }
        }
        world.step();
        let stepped = self.units.par_iter_mut().with_min_len(ENGINES).filter(|o| o.due > 0);
        stepped.for_each(|own| own.bay.after(world));
        self.time += DT;
        let end = Instant::now();
        let mut r = FleetReading { time: self.time, rpm: (f64::INFINITY, 0.0), shifts: self.shifts, finite: true };
        for Own { unit, bay, .. } in &self.units {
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
        let mut units = Vec::with_capacity(self.units.len());
        for o in &self.units {
            units.push((&o.unit, o.bay.save()?, o.near));
        }
        part::write(&(self.stand.save()?, units, (self.time, self.shifts, self.home), self.reading), "the fleet")
    }

    /// Reads [`Self::save`]'s bytes back into a fleet of the same mix and size.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save; what was read before the error is then kept, and it is not to be stepped.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (stand, units, at, reading): (Vec<u8>, Vec<Kept>, _, _) = part::read(bytes, "the fleet")?;
        self.stand.load(&stand)?;
        for (own, (was, line, near)) in self.units.iter_mut().zip(units) {
            (own.unit, own.near) = (was, near);
            own.bay.load(&line)?;
        }
        ((self.time, self.shifts, self.home), self.reading) = (at, reading);
        Ok(())
    }
}
