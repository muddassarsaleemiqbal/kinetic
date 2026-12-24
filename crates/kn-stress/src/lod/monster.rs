//! L2 (`docs/design/lod.md` §5.1): scene I's 100,080-part road train, with its hydraulics and its harness, on a road
//! 4 km from the player, who flies in at 40 m/s, boards it, deletes a part, breaks the end off a wagon, and leaves.
//!
//! - **Far (LOD3)** the train is a vehicle on its road: its tractor's engine map, its driver, its fuel. Its bodies,
//!   its networks' factors and its welds' frames are gone; its breaks and edits, its bodies' places about its cab, its
//!   oil's pressures and its cables' and batteries' states are kept.
//! - **Nearer (LOD2)** it is made again off the simulation's thread, its harness stepped through the time it was away,
//!   and taken up two seconds after it was asked for whatever the machine: every body and every network, at 30 Hz,
//!   with no welds' frames.
//! - **Nearer still (LOD1)** its frames are taken up, built the same way, and it steps and its welds are checked at
//!   60 Hz.
//! - **Aboard and round it (LOD0)** it is scene I: 240 Hz, its cylinders cycling and its switches thrown every step.
//!
//! Its hydraulics rest while nobody works them and step at the full rate until they are at rest, at every tier; only
//! then can it go to LOD3. Its tractor's driver and engine step at 10 Hz at every tier ([`road`]).

mod bench;
mod near;
mod road;
mod vehicle;
mod view;
mod visit;

use std::time::Instant;

use rayon::prelude::*;

use kn_couple_lod::{Levels, LevelsSave};
use kn_lod_core::{SimEntityId, SimLod, TierCosts, WorkUnits};

pub use bench::{TrainMeasure, measure};
pub use view::{PartKind, TrainPart};
pub use visit::{Phase, Plan};

use crate::hash::Hasher;
use crate::save::{Whole, part};
use road::{Order, ahead};
use vehicle::{Built, Vehicle, VehicleSave, millimetres, timed};
use visit::{BESIDE, Player};

/// Master ticks a frame.
const FRAME: u64 = 4;
/// Where the first train starts along the road, m, and how far behind it each further one does.
pub(super) const START: f64 = 10_000.0;
const BEHIND: f64 = 1_000.0;
/// The simulation's budget for one such vehicle and its costs at each tier, work units a frame: scene I's whole budget
/// is the frame's (`PLAN.md` §17.3), a train at 60 and at 30 Hz a quarter and an eighth of its share, and a vehicle on
/// its road nothing to speak of; and what a tier change itself costs (§4.1).
const BUDGET: u64 = 40_000;
const COSTS: [u64; 5] = [32_000, 6_000, 1_500, 1, 0];
const SWITCH: WorkUnits = WorkUnits(8_000);

/// How big a vehicle is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Size {
    /// Wagons of 1,390 welded parts.
    pub wagons: usize,
    /// Sets of 40 cylinders with their four pumps.
    pub rigs: u32,
    /// Zones of 50 circuits.
    pub zones: usize,
}

impl Size {
    /// Scene I's: 100,080 parts, 640 cylinders and 4,400 circuits.
    pub const WHOLE: Self = Self { wagons: 72, rigs: 16, zones: 88 };
}

/// What a frame took, s.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FrameTimes {
    /// All of it.
    pub total: f64,
    /// Choosing tiers, taking builds up and changing tiers.
    pub lod: f64,
}

/// The scene.
pub struct RoadTrain {
    levels: Levels<(Built, f64)>,
    vehicles: Vec<Vehicle>,
    player: Player,
    plan: Plan,
    now: u64,
    times: FrameTimes,
    /// Tier changes so far, finer and coarser.
    changes: (u32, u32),
    /// What the slowest build taken up took, s.
    slowest: f64,
}

/// A save of the scene.
#[derive(serde::Serialize, serde::Deserialize)]
struct Saved {
    levels: LevelsSave,
    vehicles: Vec<VehicleSave>,
    player: Player,
    now: u64,
    changes: (u32, u32),
}

impl RoadTrain {
    /// `k` vehicles of `size` a kilometre apart, the player making visits as `plan` says; `None` if one cannot be
    /// built.
    #[must_use]
    pub fn new(k: u32, size: Size, plan: Plan) -> Option<Self> {
        let k = k.max(1);
        let vehicles = (0..k)
            .map(|i| Vehicle::new(u64::from(i), size, START - BEHIND * f64::from(i)))
            .collect::<Option<Vec<_>>>()?;
        let mut levels = Levels::new(WorkUnits(BUDGET * u64::from(k)), 1);
        for v in &vehicles {
            levels.manager.add(v.id, (TierCosts(COSTS.map(WorkUnits)), SWITCH), SimLod::Statistical);
        }
        let player = Player::new(plan.from);
        Some(Self {
            levels,
            vehicles,
            player,
            plan,
            now: 0,
            times: FrameTimes::default(),
            changes: (0, 0),
            slowest: 0.0,
        })
    }

    /// Waits for the builds the next frame takes up, as a bench does before it times it: the game has two seconds for
    /// one, and a bench runs through them in a few tenths.
    pub fn wait(&mut self) {
        self.levels.wait(self.now + FRAME);
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        let start = Instant::now();
        let (from, to) = (self.now, self.now + FRAME);
        let was = self.vehicles.first().map_or(0.0, |v| v.place(from).0);
        kn_physics::wide(|| self.vehicles.par_iter_mut().for_each(|v| v.go(from, to)));
        self.now = to;
        let (at, speed) = self.vehicles.first().map_or((0.0, 0.0), |v| v.place(to));
        self.visit(ahead(at - was), speed);
        let managing = Instant::now();
        self.manage(at);
        self.times = FrameTimes { total: start.elapsed().as_secs_f64(), lod: managing.elapsed().as_secs_f64() };
    }

    /// The player's part of the frame, on the first vehicle.
    fn visit(&mut self, moved: f64, speed: f64) {
        let asked = self.player.go(&self.plan, (self.now, FRAME), (moved, speed));
        let now = self.now;
        let Some(v) = self.vehicles.first_mut() else { return };
        if let Some(stop) = asked.stop {
            v.order(if stop { Order::Stop } else { Order::Go });
        }
        if let Some(work) = asked.work {
            v.work(work.then_some(now));
        }
        if let Some(train) = v.train() {
            if asked.edits[0] {
                train.edit(now);
            }
            if asked.edits[1] {
                train.break_off(now);
            }
        }
    }

    /// The tiers at this frame's boundary, the first vehicle's cab at `at`.
    fn manage(&mut self, at: f64) {
        let now = self.now;
        let aboard = matches!(self.player.phase, Phase::Aboard(_));
        let inputs: Vec<_> = self
            .vehicles
            .iter()
            .enumerate()
            .map(|(k, v)| {
                let gap = self.player.gap + ahead(at - v.place(now).0);
                v.inputs(gap, self.player.closing, aboard && k == 0)
            })
            .collect();
        let anchor = [0, 0, millimetres(BESIDE)];
        let vehicles = &mut self.vehicles;
        let boundary = self.levels.boundary(now, (anchor, &inputs), |id, tier| {
            let v = vehicles.iter_mut().find(|v| v.id == id);
            v.map_or_else(
                || (kn_lod_manager::PrepKind::Standard, timed(vehicle::nothing())),
                |v| {
                    let (kind, work) = v.build(tier, now);
                    (kind, timed(work))
                },
            )
        });
        let Some(boundary) = boundary else { return };
        for (job, _, built) in boundary.built {
            let (built, took) = built.map_or((None, 0.0), |(built, took)| (Some(built), took));
            self.slowest = self.slowest.max(took);
            if let Some(v) = self.vehicle(job.entity) {
                v.take(built);
            }
        }
        for id in boundary.evaluation.evicted {
            if let Some(v) = self.vehicle(id) {
                v.drop_built();
            }
        }
        for c in boundary.evaluation.taken {
            if c.to < c.from {
                self.changes.0 += 1;
            } else {
                self.changes.1 += 1;
            }
            if let Some(v) = self.vehicle(c.entity) {
                v.change(c.to, now);
            }
        }
    }

    fn vehicle(&mut self, id: SimEntityId) -> Option<&mut Vehicle> {
        self.vehicles.iter_mut().find(|v| v.id == id)
    }

    /// What the last frame took.
    #[must_use]
    pub const fn times(&self) -> FrameTimes {
        self.times
    }

    /// What the slowest build taken up took, s, of the two seconds it had.
    #[must_use]
    pub const fn slowest(&self) -> f64 {
        self.slowest
    }

    /// What its vehicles cost a frame at the tiers they are at.
    #[must_use]
    pub fn cost(&self) -> WorkUnits {
        self.vehicles.iter().fold(WorkUnits(0), |sum, v| sum + TierCosts(COSTS.map(WorkUnits)).at(v.tier()))
    }

    /// What there is to see of it.
    #[must_use]
    pub fn reading(&self) -> TrainReading {
        let Some(v) = self.vehicles.first() else { return TrainReading::default() };
        let (charge, blown) = v.near().map_or((0.0, 0), near::Near::holds);
        let (worst, broken, pieces, checks) =
            v.near().and_then(|n| n.train().train()).map_or((0.0, 0, 0, 0), |t| t.tally());
        let agent = v.agent();
        TrainReading {
            tier: v.tier().index(),
            phase: self.player.phase,
            visits: self.player.visits,
            gap: self.player.gap,
            at: v.place(self.now).0,
            speed: v.place(self.now).1,
            fuel: agent.map_or(0.0, |a| a.fuel.value()),
            run: agent.map_or(0.0, |a| a.odometer.value()),
            charge,
            blown,
            worst,
            broken,
            pieces: (pieces, v.left().len()),
            checks,
            kept: v.kept(),
            changes: self.changes,
        }
    }

    /// What went wrong, if anything did: a build that failed, a state that could not be read back.
    #[must_use]
    pub fn wrong(&self) -> Option<&str> {
        self.vehicles.iter().find_map(|v| v.wrong.as_deref())
    }

    /// Solves that failed, and solves that did not settle, in the vehicles now simulated.
    #[must_use]
    pub fn faults(&self) -> (u32, u32) {
        self.vehicles
            .iter()
            .filter_map(Vehicle::near)
            .map(near::Near::faults)
            .fold((0, 0), |a, b| (a.0 + b.0, a.1 + b.1))
    }
}

/// What there is to see of the scene's first vehicle.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TrainReading {
    /// Its tier, 0 for LOD0.
    pub tier: usize,
    /// Where the player is in the visit, and visits finished.
    pub phase: Phase,
    /// See `phase`.
    pub visits: u32,
    /// The player's distance to its cab, m.
    pub gap: f64,
    /// Where it is along its road, m, its speed, m/s, the fuel it carries, kg, and how far it has run, m.
    pub at: f64,
    /// See `at`.
    pub speed: f64,
    /// See `at`.
    pub fuel: f64,
    /// See `at`.
    pub run: f64,
    /// Its batteries' charge, C, and its fuses blown, while it is near.
    pub charge: f64,
    /// See `charge`.
    pub blown: usize,
    /// Its worst weld at the last checks, a share of steel's ultimate strength; the welds broken in it; the pieces
    /// lying by it and those it has left behind; and the weld checks made.
    pub worst: f64,
    /// See `worst`.
    pub broken: usize,
    /// See `worst`.
    pub pieces: (usize, usize),
    /// See `worst`.
    pub checks: u64,
    /// What is kept of it while it is far, bytes.
    pub kept: usize,
    /// Tier changes so far, finer and coarser.
    pub changes: (u32, u32),
}

impl Whole for RoadTrain {
    fn frame(&mut self) {
        Self::frame(self);
    }

    fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        for v in &self.vehicles {
            v.hash_into(&mut h);
        }
        h.f64(self.player.gap);
        h.u64(u64::from(self.changes.0) << 32 | u64::from(self.changes.1));
        h.finish()
    }

    fn save(&self) -> Result<Vec<u8>, String> {
        let vehicles = self.vehicles.iter().map(Vehicle::save).collect::<Result<_, _>>()?;
        let (levels, player, now, changes) = (self.levels.save(), self.player, self.now, self.changes);
        part::write(&Saved { levels, vehicles, player, now, changes }, "the road train")
    }

    fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let saved: Saved = part::read(bytes, "the road train")?;
        part::same("the road trains", saved.vehicles.len(), self.vehicles.len())?;
        for (v, save) in self.vehicles.iter_mut().zip(saved.vehicles) {
            v.load(save)?;
        }
        (self.player, self.now, self.changes) = (saved.player, saved.now, saved.changes);
        let vehicles = &self.vehicles;
        let whole = self.levels.restore(saved.levels, |id, tier| {
            vehicles
                .iter()
                .find(|v| v.id == id)
                .map_or_else(|| timed(vehicle::nothing()), |v| timed(v.build_again(tier)))
        });
        if whole { Ok(()) } else { Err("the save has other vehicles".to_owned()) }
    }
}

#[cfg(test)]
mod tests;
