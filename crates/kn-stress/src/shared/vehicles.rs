//! The ten vehicles at full detail and the ground they work: where each stands, and each crew's own share of the time
//! its machines take on the site.

use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

use kn_couple_machines::IntakeAir;
use kn_drivetrain::differential::Bias;
use kn_math::DVec3;
use kn_physics::{BodyId, Notes, World};
use kn_terrain::{Commit, Terrain};
use kn_terrain_soil::Ledger;
use kn_terrain_world::{MacroMap, World as Ground};
use kn_units::Seconds;
use kn_weather_synoptic::Sample;

use super::{Row, Rows};
use crate::Hasher;
use crate::machines::field::{self, Kind, Plough};
use crate::seen::Moving;
use crate::terrain::halved::{self, Halved};
use crate::terrain::mud::{ENDS, Lane, RADIUS};
use crate::terrain::{Machine, trench};
use crate::traction::excavator::machine::{Gauge, HULL, excavator};
use crate::traction::mixed::{Pickup, ground::bands};

/// Pickups on their lane. With the four field machines and the excavator: ten, §3.1's machine-class count.
const PICKUPS: u32 = 5;
/// The pickups' lane's middle line, the trench and the field machines' lines, m along z. Every line runs along x from
/// near zero.
const LANE: f64 = 10.0;
const TRENCH: f64 = 40.0;
const FIELD: [f64; 4] = [60.0, 66.0, 72.0, 78.0];
/// The banded ground's rows of 2 m macro nodes: the pickups' lane and nothing past it.
const BANDED: i64 = 10;
/// The numbers the machines' edits and bodies go by: no two tools share one.
const FIRST_PICKUP: u32 = 2;
const EXCAVATOR: u32 = 9;
const FIRST_TRACTOR: u32 = 1_001;

/// The vehicles' outlines, m: a pickup's, a tractor's over its cab, and an excavator's carrier with its house on it.
const PICKUP_SIZE: DVec3 = DVec3::new(4.6, 1.5, 1.8);
const TRACTOR_SIZE: DVec3 = DVec3::new(4.2, 2.0, 1.8);
const HOUSE: f64 = 1.8;

/// A crew's time on the site, ns, shared with its machines.
type Clock = Arc<AtomicU64>;

/// Adds `time` to a clock.
fn lap(clock: &Clock, time: Duration) {
    clock.fetch_add(u64::try_from(time.as_nanos()).unwrap_or(u64::MAX), Ordering::Relaxed);
}

/// A machine whose whole time on the site goes to a clock.
struct Clocked {
    inner: Box<dyn Machine>,
    clock: Clock,
}

impl Clocked {
    /// `does` with its machine's halves, on its clock.
    fn half<T: Default>(&mut self, does: impl FnOnce(&mut dyn Halved) -> T) -> T {
        let start = Instant::now();
        let out = self.inner.halved().map(does).unwrap_or_default();
        lap(&self.clock, start.elapsed());
        out
    }
}

impl Halved for Clocked {
    fn begin(&mut self, world: &mut World) {
        self.half(|h| h.begin(world));
    }

    fn look(&mut self, world: &World, ground: &Ground) -> Notes {
        self.half(|h| h.look(world, ground))
    }

    fn set(&mut self, world: &mut World, ground: &Ground) {
        self.half(|h| h.set(world, ground));
    }

    fn tell(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        self.half(|h| h.tell(world, ground))
    }

    fn rest(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        self.half(|h| h.rest(world, ground, out));
    }
}

impl Machine for Clocked {
    fn halved(&mut self) -> Option<&mut dyn Halved> {
        if self.inner.halved().is_some() { Some(self) } else { None }
    }

    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let start = Instant::now();
        self.inner.prepare(world, ground);
        lap(&self.clock, start.elapsed());
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        let start = Instant::now();
        self.inner.commits(world, ground, out);
        lap(&self.clock, start.elapsed());
    }

    fn fill(&mut self, world: &mut World, id: u32, soil: &mut Ledger) -> bool {
        self.inner.fill(world, id, soil)
    }

    fn breathe(&mut self, air: &IntakeAir) {
        self.inner.breathe(air);
    }

    fn weathered(&mut self, sample: &Sample, world: &World, dt: Seconds) {
        self.inner.weathered(sample, world, dt);
    }

    fn carried(&self) -> Ledger {
        self.inner.carried()
    }

    fn describe(&self) -> String {
        self.inner.describe()
    }

    fn show(&self, world: &World, out: &mut Moving) {
        self.inner.show(world, out);
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        self.inner.save_state()
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        self.inner.load_state(bytes)
    }

    fn hash(&self, h: &mut Hasher) {
        self.inner.hash(h);
    }
}

/// A field machine (`machines::field`) as a machine on a terrain site: let down onto its tyres and its plough lowered
/// as on its own field, its tyres' time on a clock of their own.
struct Ploughing {
    machine: field::Machine,
    time: f64,
    tyres: Clock,
}

impl Halved for Ploughing {
    fn begin(&mut self, world: &mut World) {
        self.machine.begin(world);
    }

    fn look(&mut self, world: &World, ground: &Ground) -> Notes {
        let settings = world.settings();
        let (g, dt) = (-settings.gravity.y, settings.step.value());
        let notes = self.machine.look(world, ground, field::eased(self.time, g), dt);
        self.time += dt;
        notes
    }

    fn set(&mut self, world: &mut World, ground: &Ground) {
        self.machine.set(world, ground);
    }

    fn tell(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        let told = self.machine.after(world, ground);
        lap(&self.tyres, self.machine.take_tyres());
        told
    }
}

impl Machine for Ploughing {
    fn halved(&mut self) -> Option<&mut dyn Halved> {
        Some(self)
    }

    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        halved::prepare(self, world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        halved::commits(self, world, ground, out);
    }

    fn fill(&mut self, _: &mut World, _: u32, _: &mut Ledger) -> bool {
        false
    }

    fn breathe(&mut self, air: &IntakeAir) {
        self.machine.breathe(*air);
    }

    fn weathered(&mut self, sample: &Sample, world: &World, dt: Seconds) {
        self.machine.weathered(sample, world, dt);
    }

    fn carried(&self) -> Ledger {
        Ledger::default()
    }

    fn show(&self, _: &World, _: &mut crate::seen::Moving) {}

    fn describe(&self) -> String {
        format!("field machine, {:.1} s in", self.time)
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        crate::save::part::write(&(self.machine.save()?, self.time), "a field machine on a site")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (machine, time): (Vec<u8>, f64) = crate::save::part::read(bytes, "a field machine on a site")?;
        self.machine.load(&machine)?;
        self.time = time;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.time);
    }
}

/// A field machine of `kind` with its rear axle over `at`, its tyres numbered from `id`, as a machine on a terrain site;
/// and its chassis.
pub(crate) fn field_machine(world: &mut World, at: DVec3, kind: Kind, id: u32) -> Option<(Box<dyn Machine>, BodyId)> {
    let machine = field::Machine::new(world, at, kind, id)?;
    let chassis = machine.chassis();
    Some((Box::new(Ploughing { machine, time: 0.0, tyres: Clock::default() }), chassis))
}

/// The site's crews' clocks: what of the site's time is tyres' and tracks', and what engines' and drivelines'.
pub(super) struct Clocks {
    pickups: Clock,
    field: Clock,
    field_tyres: Clock,
    excavator: Arc<Gauge>,
    /// Traction's and the machines' time when last read, ns.
    last: [u64; 2],
}

impl Clocks {
    /// Splits `site` ms of the site's time since the last call, `ground` of it the terrain's own step, into the terrain's, traction's and the
    /// machines' rows. The vehicles run their clocks side by side, so where those come to more than what the ground left, each has its share of that.
    pub(super) fn split(&mut self, (site, ground): (f64, f64), rows: &mut Rows) {
        let read = |c: &Clock| c.load(Ordering::Relaxed);
        let tyres = read(&self.field_tyres);
        let traction = read(&self.pickups) + tyres + self.excavator.nanos();
        let machines = read(&self.field).saturating_sub(tyres);
        let since = |now: u64, last: u64| u32::try_from(now.saturating_sub(last)).map_or(f64::MAX, f64::from) / 1e6;
        let (t, m) = (since(traction, self.last[0]), since(machines, self.last[1]));
        self.last = [traction, machines];
        let left = (site - ground).max(0.0);
        let share = if t + m > left { left / (t + m) } else { 1.0 };
        let (t, m) = (t * share, m * share);
        rows.add(Row::Traction, t);
        rows.add(Row::Machines, m);
        rows.add(Row::Terrain, (site - t - m).max(0.0));
    }
}

/// A vehicle at full detail: its main body, its outline for the wind, and whether it works with its engine loaded.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Vehicle {
    pub(super) body: BodyId,
    pub(super) size: DVec3,
    pub(super) working: bool,
}

/// The vehicles, the ground under them and their clocks.
pub(super) struct Fleet {
    pub(super) terrain: Terrain,
    pub(super) machines: Vec<Box<dyn Machine>>,
    pub(super) clocks: Clocks,
    pub(super) vehicles: Vec<Vehicle>,
}

/// The ground: T1's loam, clay and sand, C1's bands laid over the pickups' lane.
fn ground() -> MacroMap {
    let mut map = trench::ground();
    bands(&mut map, BANDED);
    map
}

impl Fleet {
    /// The ten vehicles in `world`, on their own ground. `None` where one cannot be built.
    pub(super) fn new(world: &mut World) -> Option<Self> {
        let map = ground();
        let (pickups, field, field_tyres) = (Clock::default(), Clock::default(), Clock::default());
        let mut machines: Vec<Box<dyn Machine>> = Vec::new();
        let mut vehicles = Vec::new();
        let lane = Lane { z: LANE, ends: ENDS, radius: RADIUS };
        for k in 0..PICKUPS {
            let s = lane.length() * f64::from(k) / f64::from(PICKUPS);
            let pickup = Pickup::new(world, FIRST_PICKUP + k, (lane, s), Arc::default())?;
            vehicles.push(Vehicle { body: pickup.chassis(), size: PICKUP_SIZE, working: false });
            machines.push(Box::new(Clocked { inner: Box::new(pickup), clock: Arc::clone(&pickups) }));
        }
        let kinds = [
            Kind::tractor(Bias::Open, Plough::THREE),
            Kind::tractor(Bias::Helical { tbr: 2.5 }, Plough::THREE),
            Kind::loader(),
            Kind::loader(),
        ];
        for ((n, kind), z) in (0u32..).zip(kinds).zip(FIELD) {
            let machine = field::Machine::new(world, DVec3::Z * z, kind, FIRST_TRACTOR + 4 * n)?;
            vehicles.push(Vehicle { body: machine.frame().chassis, size: TRACTOR_SIZE, working: true });
            let inner = Box::new(Ploughing { machine, time: 0.0, tyres: Arc::clone(&field_tyres) });
            machines.push(Box::new(Clocked { inner, clock: Arc::clone(&field) }));
        }
        let (digging, gauge, hull) = excavator(world, &map, (EXCAVATOR, TRENCH))?;
        vehicles.push(Vehicle { body: hull, size: DVec3::new(HULL.x, HULL.y + HOUSE, HULL.z), working: true });
        machines.push(digging);
        let mut terrain = Terrain::new(map);
        trench::pit(&mut terrain, &[TRENCH]);
        let clocks = Clocks { pickups, field, field_tyres, excavator: gauge, last: [0; 2] };
        Some(Self { terrain, machines, clocks, vehicles })
    }
}
