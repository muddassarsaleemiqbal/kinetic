//! Tractors ploughing on soil (DT-04 on the ground; bench 4 and scene M4): MECH-05's 4.5 L diesel on its governor
//! drives DT-04's 18F/6R powershift, a 24:1 final drive and a differential to two 650/65R38 rear tyres standing on the
//! terrain's loam (`kn_couple_traction::GroundTyre`, `docs/decisions.md` §348), its front wheels rolling free on
//! 540/65R28 tyres, and draws a mounted plough through a compliant hitch ([`machine`], [`build`]).
//!
//! **The plough's draft** is ASABE D497.7's (Table 1) for a mouldboard plough, `D = F_i (A + C S²) W T` newtons, `A` =
//! 652, `C` = 5.1, `S` the speed in km/h, `W` its width in metres and `T` its depth in centimetres, `F_i` = 0.70 for
//! a medium (loam) texture. It acts on the plough's body against its travel, so the **drawbar pull** is the force the
//! hitch's spring carries: the draft plus what accelerating the plough takes. That is what a dynamometer in the
//! drawbar reads (OECD Code 2), and it has passed the hitch's compliance, as `docs/decisions.md` §310 asked of the
//! pull's window.
//!
//! A field holds any number of machines side by side on one terrain, each its own tree in one world.

use core::f64::consts::PI;
use std::time::Instant;

use kn_drivetrain::differential::Bias;
use kn_math::DVec3;
use kn_physics::{Settings, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{MacroMap, Strata, World as Ground, least};
use kn_units::Seconds;
use rayon::prelude::*;

pub mod build;
pub mod machine;
#[cfg(test)]
mod tests;

pub use machine::{FINAL, Kind, Machine};

use super::tractor::RATED;
use crate::save::part;

const DT: f64 = 1.0 / 240.0;
/// ASABE D497.7's mouldboard plough: `A`, `C` and `F_i` for a medium texture.
const D497: (f64, f64, f64) = (652.0, 5.1, 0.70);
/// Below this speed the draft falls with it to none at rest, m/s: the plough's body only resists moving.
const CREEP: f64 = 0.05;
/// The weight is let down onto the tyres by a half cosine over this, s, so the soil is pressed without the overshoot a
/// dropped tractor would leave in it.
const SET_DOWN: f64 = 1.0;
/// The plough is lowered to its depth by a half cosine over this, s.
const LOWER: f64 = 2.0;
/// Machines side by side are this far apart, m.
const SPACING: f64 = 6.0;

/// What a tractor's dynamometer and its instruments show.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FieldReading {
    /// Time, s.
    pub time: f64,
    /// The chassis's speed along its heading, m/s.
    pub speed: f64,
    /// The engine's speed, rpm.
    pub engine_rpm: f64,
    /// The engine's brake torque as its ECU knows it, N·m.
    pub engine_torque: f64,
    /// The group engaged, from 1.
    pub group: usize,
    /// The range engaged, from 1.
    pub range: usize,
    /// Whether a group step is under way.
    pub shifting: bool,
    /// The hitch spring's force, N: the drawbar pull.
    pub pull: f64,
    /// The plough's draft, N.
    pub draft: f64,
    /// The rear wheels' travel reduction, `1 − v / (ω r₀)` against their free radius (OECD Code 2's wheel slip is
    /// against the radius measured at no drawbar load, a few percent less).
    pub slip: f64,
    /// The rear left, rear right, front left and front right tyres' loads, N.
    pub loads: [f64; 4],
    /// The rear tyres' sinkage, m.
    pub sinkage: [f64; 2],
    /// The chassis's centre across its start's heading, m.
    pub lateral: f64,
}

/// A mounted mouldboard plough: its width (m) and depth (cm).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Plough {
    /// Its width, m.
    pub width: f64,
    /// Its depth, cm.
    pub depth: f64,
}

impl Plough {
    /// None: the hitch carries nothing.
    pub const NONE: Self = Self { width: 0.0, depth: 0.0 };

    /// Three 40 cm bottoms 20 cm deep: 15.2 kN at 7 km/h in loam.
    pub const THREE: Self = Self { width: 1.2, depth: 20.0 };

    /// Its draft at `speed` m/s, N: ASABE D497.7's, falling to none at rest.
    #[must_use]
    pub fn draft(&self, speed: f64) -> f64 {
        let (a, c, f) = D497;
        let s = speed.max(0.0) * 3.6;
        let full = f * (a + c * s * s) * self.width * self.depth;
        full * (speed / CREEP).clamp(0.0, 1.0)
    }
}

impl Kind {
    /// A ploughing tractor: 2,200 rpm rated, no converter, group 3 range 2, its differential `bias`ed.
    #[must_use]
    pub const fn tractor(bias: Bias, plough: Plough) -> Self {
        Self { rated: RATED, converter: false, gear: (2, 1), bias, locked: false, plough }
    }

    /// A loader's driveline in the same chassis: 2,100 rpm rated through the converter, group 2 range 1, an open
    /// differential, dragging a 1.2 m blade 10 cm deep as a plough's draft (an estimate of a loader levelling).
    #[must_use]
    pub const fn loader() -> Self {
        Self {
            rated: 2100.0 * PI / 30.0,
            converter: true,
            gear: (1, 0),
            bias: Bias::Open,
            locked: false,
            plough: Plough { width: 1.2, depth: 10.0 },
        }
    }
}

/// At `time` from the start under gravity `g`, the weight still held off a machine's tyres, N, and the share of its
/// depth its plough is at.
pub(crate) fn eased(time: f64, g: f64) -> (f64, f64) {
    let ramp = |t: f64| 0.5 - 0.5 * libm::cos(PI * t.clamp(0.0, 1.0));
    (Machine::weight(g) * (1.0 - ramp(time / SET_DOWN)), ramp(time / LOWER))
}

/// Machines on flat loam.
pub struct Field {
    world: World,
    terrain: Terrain,
    machines: Vec<Machine>,
    time: f64,
}

impl Field {
    /// The `kinds` side by side on flat loam, each facing `+x`, `6 m` apart across. `None` if a part cannot be built.
    #[must_use]
    pub fn new(kinds: &[Kind]) -> Option<Self> {
        let mut world = World::new(Settings { step: Seconds::new(DT), ..Settings::default() });
        world.set_machine_solver(true);
        let terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 125_000)])));
        let mut machines = Vec::with_capacity(kinds.len());
        for (k, kind) in kinds.iter().enumerate() {
            let n = u32::try_from(k).ok()?;
            let at = DVec3::new(0.0, 0.0, SPACING * f64::from(n));
            machines.push(Machine::new(&mut world, at, *kind, 1 + 4 * n)?);
        }
        Some(Self { world, terrain, machines, time: 0.0 })
    }

    /// One machine of `kind`.
    #[must_use]
    pub fn one(kind: Kind) -> Option<Self> {
        Self::new(&[kind])
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// Time, s.
    #[must_use]
    pub const fn time(&self) -> f64 {
        self.time
    }

    /// The world, to read.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// The machines.
    #[must_use]
    pub fn machines(&self) -> &[Machine] {
        &self.machines
    }

    /// The machines, to shift or re-hitch.
    pub fn machines_mut(&mut self) -> &mut [Machine] {
        &mut self.machines
    }

    /// Machine `k`'s reading.
    #[must_use]
    pub fn reading(&self, k: usize) -> FieldReading {
        self.machines.get(k).map_or_else(FieldReading::default, |m| m.read(&self.world, self.time))
    }

    /// Steps machine `k`'s group by `by` under load.
    pub fn shift(&mut self, k: usize, by: isize) {
        if let Some(m) = self.machines.get_mut(k) {
            m.shift(by);
        }
    }

    /// The terrain's world.
    #[must_use]
    pub fn terrain_world(&self) -> &kn_terrain_world::World {
        self.terrain.world()
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        self.step_timed();
    }

    /// One 240 Hz step, timed: the machines' own share (engines, drivelines, hitches and tyres before and after the
    /// world's step) and the whole step with the world's and the terrain's, s.
    pub fn step_timed(&mut self) -> (f64, f64) {
        let start = Instant::now();
        let (held, lowered) = eased(self.time, -self.world.settings().gravity.y);
        Self::looks(&mut self.machines, &self.world, self.terrain.world());
        for m in &mut self.machines {
            m.before(&mut self.world, self.terrain.world(), (held, lowered), DT);
        }
        let before = start.elapsed().as_secs_f64();
        self.world.step();
        let stepped = start.elapsed().as_secs_f64();
        let mut commits = Vec::new();
        for m in &mut self.machines {
            commits.extend(m.after(&self.world, self.terrain.world()));
        }
        let after = start.elapsed().as_secs_f64();
        let _ = self.terrain.step(commits, &Weather::default(), Seconds::new(DT));
        self.time += DT;
        (before + after - stepped, start.elapsed().as_secs_f64())
    }

    /// Every machine's tyres looking at the ground at once. One machine's four wheels are a fifth of a millisecond's
    /// work, too little to hand to another thread, so a machine looks on the thread it is on; twenty machines' wheels
    /// are worth splitting, and the look reads poses and the ground alone, so each machine's is the same whoever takes
    /// it (`research/speed-tricks-2026-12.md` §2.4).
    fn looks(machines: &mut [Machine], world: &World, ground: &Ground) {
        let least = least(machines.len(), 4 * 40);
        machines.par_iter_mut().with_min_len(least).for_each(|m| m.foresee(world, ground));
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.time + seconds;
        while self.time < end - 0.5 * DT {
            self.step();
        }
    }

    /// Its save: its world's, its terrain's, each machine's and its time.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let world = self.world.save().map_err(|e| format!("saving the field's world: {e}"))?;
        let terrain = self.terrain.save().map_err(|e| format!("saving the field's terrain: {e:?}"))?;
        let machines = self.machines.iter().map(Machine::save).collect::<Result<Vec<_>, _>>()?;
        part::write(&(world, terrain, machines, self.time), "the field")
    }

    /// Reads [`Self::save`]'s bytes back into a field of the same machines.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save; what was read before the error is then kept, and it is not to be stepped.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (world, terrain, machines, time): (Vec<u8>, Vec<u8>, Vec<Vec<u8>>, f64) = part::read(bytes, "the field")?;
        part::same("the machines", machines.len(), self.machines.len())?;
        self.world = World::restore(&world).map_err(|e| format!("reading the field's world: {e}"))?;
        let ground = self.terrain.world().ground().clone();
        self.terrain = Terrain::restore(ground, &terrain).map_err(|e| format!("reading the field's terrain: {e:?}"))?;
        for (m, bytes) in self.machines.iter_mut().zip(&machines) {
            m.load(bytes)?;
        }
        self.time = time;
        Ok(())
    }
}
