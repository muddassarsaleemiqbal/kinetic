//! L4, the town's grid (`lod.md` §5.1): Scene D's 5,000 buses at ×1 as a hundred streets' feeders in rows across 4 km,
//! every half feeder reduced to its exact equivalent while nobody is near it and nothing is wrong on it; ninety cars
//! charging and ten gensets in parallel on its streets; and a thunderstorm that flashes a line over every two seconds.
//!
//! - **What wakes a street:** a strike on it, before the step is solved, so the fault is seen on the very step; the player
//!   within [`NEAR`]. It sleeps again a second after the last of them, once its feeder's breakers are closed.
//! - **What an equivalent must not hide.** Breakers, gensets, cars' posts and Scene D's fault points stay in the solve,
//!   joined to nodes no reduction takes, so a breaker's release reads the same current whether its street is reduced or
//!   whole. [`Tiers::Whole`] keeps every street whole and every car on every tick: the twin the test compares with.

mod view;

use std::time::Instant;

use kn_math::Complex;
use kn_net::ac::{Breaker, Fault, FaultKind};
use kn_net::{Handle, Network};

use super::ev::Ev;
use super::genset::Genset;
use super::storm::{Storm, Strike};
use super::street::{Flash, Street};
use crate::composite::Part;
use crate::machines::specs::OMEGA_50;
use crate::save::{Whole, load_stage, part, save_stage};
use crate::scenes::grid::{self, BUSES, Controls, Feeder, Grid, Size};
use crate::scenes::machine::coupled_world;
use crate::{Hasher, Stage};
pub use view::{Arc, BreakerView, Post, PostKind, StreetView};

/// A span's length, m (the grid's cable runs 30 m a bus), and the rows' pitch north, m.
const SPAN: f64 = 30.0;
const ROW: f64 = 400.0;
/// A bus's load a phase, W: the after-diversity demand of a street's homes, so twenty-five feeders with their cars load
/// a 1 MVA station fully. Scene D's own loads, eight times a station's rating, are a solver's load, not a town's: its
/// buses sag below any charger's band.
const HOMES: (f64, f64) = (50.0, 350.0);
/// Buses between the points a line may flash over at.
const FLASHES: usize = 5;
/// The bus along a feeder where its car or its genset is.
const POST: usize = 11;
/// One feeder in ten has a genset, the others a car.
const SETS: usize = 10;
/// A street with the player this near is whole, m; one farther than the second number may sleep.
const NEAR: (f64, f64) = (120.0, 160.0);
/// A car this near is stepped every tick, nearer than the second at 60 Hz, and farther at 10 Hz.
const CARS: (f64, f64) = (120.0, 700.0);
/// The player drives north through the middle of the town and back at 14 m/s (50 km/h).
const DRIVES: f64 = 14.0;
/// An arc's longest life where no breaker cuts it, steps: a quarter of a second, blown out by the wind (an estimate), and
/// the current it is out below, A.
const BURNS: u64 = 60;
const OUT: f64 = 1.0;

/// Which streets and cars are reduced.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tiers {
    /// By distance and by what happens on them.
    Reduced,
    /// None: every street whole and every car on every tick.
    Whole,
}

/// The town's size: stations, feeders each.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TownSize {
    /// 1 MVA stations.
    pub stations: usize,
    /// Feeders each has, of fifty buses.
    pub feeders: usize,
}

/// What has happened in the town.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TownReading {
    /// Steps taken.
    pub steps: u64,
    /// Lightning flashovers so far, and how many of them woke a reduced street.
    pub strikes: u32,
    /// See `strikes`.
    pub woken: u32,
    /// Breakers' trips.
    pub trips: usize,
    /// Streets reduced now.
    pub reduced: usize,
    /// Cars charging and gensets on the grid now.
    pub charging: usize,
    /// See `charging`.
    pub joined: usize,
    /// The gensets' output, W.
    pub output: f64,
    /// Seconds the last step took: reducing and waking, and altogether.
    pub lod: f64,
    /// See `lod`.
    pub total: f64,
}

/// The town.
pub struct GridTown {
    stage: Stage,
    grid: Grid,
    streets: Vec<Street>,
    flashes: Vec<Flash>,
    /// The arcs burning: which flash point, and since which step.
    burning: Vec<(usize, u64)>,
    cars: Vec<Ev>,
    sets: Vec<Genset>,
    storm: Storm,
    half: f64,
    tiers: Tiers,
    /// Where the player stands when not on their drive, and a flashover asked for on the next step: a lab's to set, and no
    /// part of a save.
    stood: Option<(f64, f64)>,
    asked: Option<Strike>,
    reading: TownReading,
}

/// The state [`GridTown`]'s save holds beside its stage's.
type Kept = (Controls, Vec<Street>, Vec<(usize, u64)>, Vec<Ev>, Vec<Genset>, Storm, TownReading);

/// A count as a float.
fn count(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap_or(u32::MAX))
}

/// Bus `k`'s place along a feeder from `west` at `north`.
fn place((west, north): (f64, f64), k: usize) -> (f64, f64) {
    (west + SPAN * (count(k) + 1.0), north)
}

/// Feeder `f`'s flash points, every [`FLASHES`] buses, on its two streets `first` and `first + 1`.
fn flash_points(
    net: &mut Network<Complex>,
    feeder: &Feeder,
    start: (f64, f64),
    first: usize,
    out: &mut Vec<Flash>,
) -> [Vec<usize>; 2] {
    let mut inside = [Vec::new(), Vec::new()];
    for (k, bus) in feeder.buses.iter().enumerate() {
        let half = usize::from(k >= BUSES / 2);
        let Some(elements) = inside.get_mut(half) else { continue };
        elements.extend([bus.line, bus.load]);
        if (k + 1) % FLASHES == 0 {
            let fault = net.add(Fault::new(bus.nodes));
            elements.push(fault.index());
            out.push(Flash { fault, street: first + half, at: place(start, k) });
        }
    }
    inside
}

/// The ticks between two of a car's steps, from where it and the player are.
fn cadence(tiers: Tiers, car: (f64, f64), player: (f64, f64)) -> u64 {
    let away = libm::hypot(car.0 - player.0, car.1 - player.1);
    match tiers {
        Tiers::Whole => 1,
        Tiers::Reduced if away < CARS.0 => 1,
        Tiers::Reduced if away < CARS.1 => 4,
        Tiers::Reduced => 24,
    }
}

impl GridTown {
    /// L4 at scale `k`: Scene D's four stations of twenty-five feeders `k` times over. `None` if a part cannot be built.
    #[must_use]
    pub fn new(k: u32, seed: u64, tiers: Tiers) -> Option<Self> {
        let stations = 4 * usize::try_from(k.max(1)).ok()?;
        Self::sized(TownSize { stations, feeders: 25 }, seed, tiers)
    }

    /// A town of `size`.
    #[must_use]
    pub fn sized(size: TownSize, seed: u64, tiers: Tiers) -> Option<Self> {
        let mut stage = Stage::new(coupled_world());
        let settings = kn_net::Settings::default();
        let along = grid::Street { buses: BUSES, load: HOMES };
        let size = Size { stations: size.stations, feeders: size.feeders, street: along };
        let grid = Grid::add_sized(&mut stage, size, seed, settings).quiet();
        let net = &mut stage.ac.get_mut(grid.net)?.net;
        // Feeders in rows, three to a row across the town.
        let length = SPAN * count(BUSES);
        let columns = 3;
        let rows = grid.feeders.len().div_ceil(columns);
        let half = 0.5 * count(columns) * (length + 100.0);
        let (mut flashes, mut cars, mut sets) = (Vec::new(), Vec::new(), Vec::new());
        let mut plans = Vec::new();
        for (f, feeder) in grid.feeders.iter().enumerate() {
            let west = count(f % columns) * (length + 100.0) - half;
            let north = (count(f / columns) - 0.5 * count(rows)) * ROW;
            let start = (west, north);
            plans.push((f, start, flash_points(net, feeder, start, 2 * f, &mut flashes)));
            let post = feeder.buses.get(POST)?.nodes;
            if f % SETS == SETS / 2 {
                let [head, _] = feeder.breakers;
                sets.push(Genset::new(net, post, (2 * f, 0.9 * count(sets.len()) - 1.5), vec![head])?);
            } else {
                let key = u64::try_from(f).ok()?;
                cars.push(Ev::new(net, post, key, (2 * f, place(start, POST)))?);
            }
        }
        let mut streets = Vec::with_capacity(2 * plans.len());
        for (f, start, inside) in plans {
            for (half, elements) in inside.iter().enumerate() {
                let ends = [place(start, half * BUSES / 2), place(start, (half + 1) * BUSES / 2 - 1)];
                let reduced = (tiers == Tiers::Reduced).then_some(elements.as_slice());
                streets.push(Street::new(net, f, ends, reduced).ok()?);
            }
        }
        let storm = Storm::new(seed, half);
        let burning = Vec::new();
        let reading = TownReading::default();
        let (stood, asked) = (None, None);
        Some(Self { stage, grid, streets, flashes, burning, cars, sets, storm, half, tiers, stood, asked, reading })
    }

    /// Where the player is at `t` seconds, east and north, m.
    fn player(&self, t: f64) -> (f64, f64) {
        if let Some(at) = self.stood {
            return at;
        }
        let span = 2.0 * self.half;
        let along = (DRIVES * t).rem_euclid(2.0 * span);
        (0.0, (along - span).abs() - self.half)
    }

    /// The network.
    fn net(&mut self) -> Option<&mut Network<Complex>> {
        self.stage.ac.get_mut(self.grid.net).map(|c| &mut c.net)
    }

    /// The streets woken and put to sleep before step `step`, and a strike's fault put on.
    fn tier(&mut self, step: u64, t: f64) {
        let player = self.player(t);
        let own = self.storm.strike(step, t, &self.flashes);
        let struck = self.asked.take().or(own);
        let Some(c) = self.stage.ac.get_mut(self.grid.net) else { return };
        let net = &mut c.net;
        if let Some(Strike { flash, bolted }) = struck
            && let Some(f) = self.flashes.get(flash)
        {
            self.reading.strikes += 1;
            if self.streets.get_mut(f.street).is_some_and(|s| s.wake(net, step)) {
                self.reading.woken += 1;
            }
            if let Some(fault) = net.get_mut(f.fault) {
                fault.kind = if bolted { FaultKind::ThreePhase } else { FaultKind::LineToEarth };
            }
            self.burning.retain(|&(k, _)| k != flash);
            self.burning.push((flash, step));
        }
        for (k, street) in self.streets.iter_mut().enumerate() {
            let away = street.distance(player);
            if away < NEAR.0 || (away < NEAR.1 && !street.reduced()) {
                street.wake(net, step);
                continue;
            }
            if street.reduced() {
                continue;
            }
            let burns = self.burning.iter().any(|&(f, _)| self.flashes.get(f).is_some_and(|f| f.street == k));
            let shut = |b: &Handle<Breaker>| net.get(*b).is_some_and(Breaker::closed);
            let live = self.grid.feeders.get(street.feeder).is_some_and(|f| f.breakers.iter().all(shut));
            if burns || !live {
                street.disturbed = Some(step);
            } else {
                let _ = street.settle(net, step);
            }
        }
    }

    /// The arcs whose current has been cut, or that have burned [`BURNS`] steps, put out after step `step`.
    fn quench(&mut self, step: u64) {
        let Some(c) = self.stage.ac.get_mut(self.grid.net) else { return };
        let (net, flashes) = (&mut c.net, &self.flashes);
        self.burning.retain(|&(flash, since)| {
            let Some(f) = flashes.get(flash) else { return false };
            let cut = net.get(f.fault).is_none_or(|x| x.currents().iter().all(|i| i.value() < OUT));
            let out = cut || step >= since + BURNS;
            if out && let Some(fault) = net.get_mut(f.fault) {
                fault.kind = FaultKind::None;
            }
            !out
        });
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let started = Instant::now();
        let (step, dt) = (self.reading.steps, self.stage.dt);
        let t = crate::time_of(step, dt);
        let _ = self.grid.control(&mut self.stage, t, step);
        let tiering = Instant::now();
        self.tier(step, t);
        self.reading.lod = tiering.elapsed().as_secs_f64();
        let angle = OMEGA_50 * t;
        if let Some(c) = self.stage.ac.get_mut(self.grid.net) {
            for s in &mut self.sets {
                s.before(&mut c.net, step, angle);
            }
        }
        let _ = self.stage.step();
        let player = self.player(t);
        if let Some(c) = self.stage.ac.get_mut(self.grid.net) {
            for s in &mut self.sets {
                s.after(&mut c.net, step, angle, dt);
            }
            for car in &mut self.cars {
                car.step(&mut c.net, step + 1, dt, cadence(self.tiers, car.at, player));
            }
        }
        self.quench(step);
        self.reading.steps += 1;
        self.reading.total = started.elapsed().as_secs_f64();
    }

    /// What has happened so far.
    #[must_use]
    pub fn reading(&mut self) -> TownReading {
        let mut r = self.reading;
        r.trips = self.grid.trips;
        r.reduced = self.streets.iter().filter(|s| s.reduced()).count();
        r.charging = self.cars.iter().filter(|c| c.on).count();
        r.output = self.sets.iter().map(Genset::power).sum();
        let sets = core::mem::take(&mut self.sets);
        r.joined = self.net().map_or(0, |net| sets.iter().filter(|s| s.closed(net)).count());
        self.sets = sets;
        r
    }

    /// The buses' nodes, and how many of them the reductions take out when every street sleeps.
    #[must_use]
    pub fn size(&self) -> (usize, usize) {
        let nodes = self.grid.feeders.iter().map(|f| 4 * f.buses.len()).sum();
        (nodes, self.streets.iter().map(Street::eliminated).sum())
    }

    /// What went on in it, in words.
    pub(super) fn notes(&mut self) -> Vec<(&'static str, String)> {
        let (r, (nodes, reduced)) = (self.reading(), self.size());
        vec![
            ("bus nodes", format!("{nodes}, {reduced} reduced")),
            ("streets reduced now", r.reduced.to_string()),
            ("strikes", format!("{}, {} woke a street", r.strikes, r.woken)),
            ("breaker trips", r.trips.to_string()),
            ("cars charging", r.charging.to_string()),
            ("gensets on the grid", format!("{}, {:.0} kW", r.joined, r.output / 1e3)),
        ]
    }

    /// Solves that failed or did not settle, and the largest conservation error at the last commit.
    #[must_use]
    pub fn faults(&self) -> (u32, u32, f64) {
        let (failed, unsettled) = self.stage.solve_faults();
        (failed, unsettled, self.stage.imbalance())
    }

    /// What the posts have given the cars, J, what has gone into their packs, J, and the charge, C.
    #[must_use]
    pub fn charged(&self) -> (f64, f64, f64) {
        self.cars.iter().fold((0.0, 0.0, 0.0), |(g, t, c), e| {
            let (energy, charge) = e.charged(self.reading.steps, self.stage.dt);
            (g + e.given, t + energy, c + charge)
        })
    }

    /// Every bus's potentials, a reduced street's read through its equivalent.
    #[must_use]
    pub fn potentials(&self) -> Vec<Complex> {
        let Some(c) = self.stage.ac.get(self.grid.net) else { return Vec::new() };
        let mut all: Vec<Complex> = vec![Complex::ZERO; c.net.node_count() + 1];
        for node in c.net.nodes() {
            if let Some(x) = all.get_mut(node.index()) {
                *x = c.net.potential(node);
            }
        }
        for (node, v) in self.streets.iter().filter(|s| s.reduced()).flat_map(|s| s.interior(&c.net)) {
            if let Some(x) = all.get_mut(node.index()) {
                *x = v;
            }
        }
        let buses = self.grid.feeders.iter().flat_map(|f| f.buses.iter().flat_map(|b| b.nodes));
        buses.map(|n| all.get(n.index()).copied().unwrap_or(Complex::ZERO)).collect()
    }
}

impl Whole for GridTown {
    fn frame(&mut self) {
        for _ in 0..4 {
            self.step();
        }
    }

    fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        self.stage.hash_into(&mut h);
        for s in &self.streets {
            h.u64(u64::from(s.reduced()));
        }
        for car in &self.cars {
            car.mix(&mut h);
        }
        for s in &self.sets {
            s.mix(&mut h);
        }
        h.finish()
    }

    fn save(&self) -> Result<Vec<u8>, String> {
        let mut stage = Vec::new();
        save_stage(&self.stage, &mut stage)?;
        let at = TownReading { lod: 0.0, total: 0.0, ..self.reading };
        let kept = (self.grid.controls(), &self.streets, &self.burning, &self.cars, &self.sets, &self.storm, at);
        part::write(&(stage, kept), "the town")
    }

    fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (stage, kept): (Vec<Vec<u8>>, Kept) = part::read(bytes, "the town")?;
        load_stage(&mut self.stage, &mut stage.iter())?;
        let controls;
        (controls, self.streets, self.burning, self.cars, self.sets, self.storm, self.reading) = kept;
        if self.grid.set_controls(controls) { Ok(()) } else { Err("the save has other breakers".to_owned()) }
    }
}
