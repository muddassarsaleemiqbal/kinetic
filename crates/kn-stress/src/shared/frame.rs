//! G1's world and its step: every system's crews round one multibody world and its networks, each one's time to its row.

use std::time::Instant;

use kn_physics::{Settings, World};
use kn_terrain::Weather;
use kn_units::Seconds;

use super::electrics::Electrics;
use super::people::{PLAYER, party};
use super::runoff::{DIG, flood};
use super::sky::Sky;
use super::tiers::{Held, Tiers};
use super::vehicles::{Clocks, Fleet, Vehicle};
use super::windage::Windage;
use super::{Row, Rows};
use crate::damage::{Count, Cranes, Crew, Fires, Fleet as Wearing, Step};
use crate::person::{Party, Tally};
use crate::terrain::Works;
use crate::weather::budget::town_width;
use crate::weather::{Lines, Tally as Struck};
use crate::{DT_COUPLED, Hasher, Stage};
use kn_math::DVec3;

/// Steps in a 60 fps frame.
const PER_FRAME: u32 = 4;
/// The seed of what is drawn at random: the town's loads, the harnesses, the wear already on the machines.
const SEED: u64 = 0x61;
/// Where the damage crews stand, m, each on its own ground as in DW6, clear of the vehicles' and the people's.
const CRANES: DVec3 = DVec3::new(-600.0, 0.0, 0.0);
const FIRES: DVec3 = DVec3::new(600.0, 0.0, -400.0);
const WEARING: DVec3 = DVec3::new(-2000.0, 0.0, 0.0);

/// G1: every system in one world.
pub struct Shared {
    pub(super) stage: Stage,
    pub(super) works: Works,
    pub(super) party: Party,
    pub(super) crews: Vec<Box<dyn Crew>>,
    pub(super) lines: Lines,
    pub(super) sky: Sky,
    pub(super) windage: Windage,
    pub(super) tiers: Tiers,
    pub(super) steps: u64,
    electrics: Electrics,
    vehicles: Vec<Vehicle>,
    clocks: Clocks,
}

/// Runs `work`, adding its time to `row`.
fn timed<T>(rows: &mut Rows, row: Row, work: impl FnOnce() -> T) -> T {
    let start = Instant::now();
    let out = work();
    rows.add(row, start.elapsed().as_secs_f64() * 1e3);
    out
}

impl Shared {
    /// The site at its start. `None` where a part of it cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings { step: Seconds::new(DT_COUPLED), ..Settings::default() });
        // Each machine on the solver that fits it (decision §1467).
        world.set_machine_solver(true);
        let Fleet { terrain, machines, clocks, vehicles } = Fleet::new(&mut world)?;
        let party = party(&mut world)?;
        let count = u32::try_from(vehicles.len()).ok()?;
        let crews: Vec<Box<dyn Crew>> = vec![
            Box::new(Cranes::new(&mut world, (1, SEED), CRANES)),
            Box::new(Fires::new(&mut world, (1, 1), FIRES)),
            Box::new(Wearing::new(&mut world, (count, SEED), WEARING)),
        ];
        let mut stage = Stage::new(world);
        let electrics = Electrics::add(&mut stage, vehicles.len(), SEED);
        let mut sky = Sky::new();
        let across = kn_units::Meters::new(town_width(1));
        let (lines, targets) = Lines::add(&mut stage, (1, SEED), sky.place(), across);
        sky.aim(targets);
        let mut works = Works::new(terrain, Weather::default(), machines).draining(DIG.0, DIG.1);
        flood(works.terrain_mut());
        sky.rain(sky.time(0), &mut works);
        let (windage, tiers) = (Windage::new(vehicles.iter().map(|v| (v.body, v.size))), Tiers::new(vehicles.len())?);
        Some(Self { stage, works, party, crews, lines, sky, windage, tiers, steps: 0, electrics, vehicles, clocks })
    }

    /// One 240 Hz step, each system's time added to its row.
    pub fn step(&mut self, rows: &mut Rows) {
        let step = Step { number: self.steps, now: Seconds::new(crate::time_of(self.steps, DT_COUPLED)) };
        self.before(&step, rows);
        let split = self.stage.step();
        rows.add(Row::Physics, split.physics);
        rows.add(Row::Networks, split.networks + split.coupling);
        self.steps += 1;
        self.after(&step, rows);
    }

    /// Before the world's step: the weather, then every crew's loads, drives and rows.
    fn before(&mut self, step: &Step, rows: &mut Rows) {
        let Self { stage, works, party, crews, lines, sky, windage, electrics, clocks, .. } = self;
        timed(rows, Row::Weather, || {
            let strikes = sky.step(step.number + 1, works);
            lines.strike(stage, &strikes);
            if let Some(sample) = sky.sample(step.number + 1) {
                lines.weigh(stage, &sample, kn_units::Seconds::new(1.0));
                works.breathe(&sky.intake(step.number));
                works.weathered(&sample, &stage.world, kn_units::Seconds::new(1.0));
            }
        });
        timed(rows, Row::People, || party.before(&mut stage.world));
        let start = Instant::now();
        let networks: f64 = crews.iter_mut().map(|c| c.load(&mut stage.world, step)).sum();
        rows.add(Row::Damage, start.elapsed().as_secs_f64() * 1e3 - networks);
        rows.add(Row::Networks, networks);
        timed(rows, Row::AirWater, || {
            windage.load(
                &mut stage.world,
                (&sky.air(), works.terrain()),
                sky.ground(),
                (step.number, sky.time(step.number)),
            );
        });
        let start = Instant::now();
        works.before(&mut stage.world);
        clocks.split((start.elapsed().as_secs_f64() * 1e3, 0.0), rows);
        timed(rows, Row::Networks, || {
            electrics.press(stage, step.number);
            lines.before(stage);
        });
    }

    /// After the world's step: what each crew reads back and leaves behind, and the level-of-detail manager.
    fn after(&mut self, step: &Step, rows: &mut Rows) {
        let Self { stage, works, party, crews, lines, tiers, vehicles, clocks, .. } = self;
        timed(rows, Row::Networks, || lines.after(stage));
        let start = Instant::now();
        let ground = works.after(&mut stage.world);
        clocks.split((start.elapsed().as_secs_f64() * 1e3, ground), rows);
        timed(rows, Row::RunOff, || works.drain());
        timed(rows, Row::People, || party.after(&mut stage.world));
        timed(rows, Row::Damage, || {
            for c in crews.iter_mut() {
                c.settle(&stage.world, step);
            }
        });
        timed(rows, Row::Detail, || tiers.step(step.number + 1, &stage.world, vehicles, player(party, &stage.world)));
    }

    /// One 60 fps frame of four steps.
    pub fn frame(&mut self) -> Rows {
        let mut rows = Rows::default();
        for _ in 0..PER_FRAME {
            self.step(&mut rows);
        }
        rows
    }

    /// The site's state hash: the world and its networks, the ground and the machines on it, the people, the damage, the
    /// weather and what it struck, and the tiers.
    #[must_use]
    pub fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        self.stage.hash_into(&mut h);
        self.works.mix(&mut h);
        self.party.mix(&mut h);
        for c in &self.crews {
            c.hash(&self.stage.world, &mut h);
        }
        self.lines.mix(&mut h);
        self.sky.mix(&mut h);
        self.tiers.mix(&mut h);
        h.finish()
    }

    /// The site's works: its terrain and its machines.
    #[must_use]
    pub const fn works(&self) -> &Works {
        &self.works
    }

    /// The world and the networks every system shares.
    #[must_use]
    pub const fn stage(&self) -> &Stage {
        &self.stage
    }

    /// Where each vehicle at full detail is.
    pub fn vehicles(&self) -> impl Iterator<Item = DVec3> {
        self.vehicles.iter().filter_map(|v| self.stage.world.pose(v.body).map(|p| p.position))
    }

    /// What the people have done.
    #[must_use]
    pub fn people(&self) -> Tally {
        self.party.tally()
    }

    /// What the damage crews' things did.
    #[must_use]
    pub fn damage(&self) -> Count {
        let mut out = Count::default();
        for c in &self.crews {
            c.count(&self.stage.world, &mut out);
        }
        out
    }

    /// What the lightning struck.
    #[must_use]
    pub const fn struck(&self) -> Struck {
        self.lines.tally()
    }

    /// What the level-of-detail manager holds.
    #[must_use]
    pub fn held(&self) -> Held {
        self.tiers.held()
    }
}

/// Where the player is: the first walker's pelvis, or where they set off from.
fn player(party: &Party, world: &World) -> DVec3 {
    party.walkers().next().and_then(|w| w.person.pelvis(world)).unwrap_or(PLAYER)
}
