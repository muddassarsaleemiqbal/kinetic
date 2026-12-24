//! The loader at work on a site: its driver, or a person who has taken its wheel, its levers and its pedals.

use std::sync::{Arc, Mutex, PoisonError};

use kn_couple_terrain::Bucket;
use kn_couple_traction::Laid;
use kn_math::DVec3;
use kn_physics::{BodyId, World};
use kn_terrain::Commit;
use kn_terrain_soil::Ledger;
use kn_terrain_world::{CellPos, World as Ground};
use kn_units::Meters;

use super::build::{Bodies, FOLD};
use super::driver::{Driver, Leg, Shuttle, Tip, toe};
use super::geometry::ARM_RANGE;
use super::machine::{Hands, Loader, Reading};
use crate::Hasher;
use crate::save::part;
use crate::terrain::Machine;
use crate::traction::bench::haul::{Panel, Parts};

/// A person's speeds, m/s: at the pile, with the arms down and going ahead, and otherwise.
const GOES: [f64; 2] = [1.7, 4.0];
/// How fast his turning of the wheel moves the fold he asks, rad/s, and how far ahead of the machine it may run, rad.
const TURNS: f64 = 0.45;
const LEADS: f64 = 0.12;
/// How fast he has the engine run standing with a lever over, as a share of its rated speed.
const REVS: f64 = 0.9;
/// The speed from which his arms hang on ride control's gas, m/s.
const RIDES: f64 = 1.4;
/// How much higher than the yard a heap is, m.
const HEAP: f64 = 0.3;

/// A person's hands and feet, each from −1 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Grip {
    /// Ahead (+) or back; let go, his foot is on the brake.
    pub drive: f64,
    /// The steering wheel turned left (+) or right; let go, it stays as it is.
    pub turn: f64,
    /// The arms up (+) or down.
    pub arms: f64,
    /// The bucket rolled back (+) or tipped.
    pub bucket: f64,
    /// Whether he has the parking brake on, and the engine's key off.
    pub parks: bool,
    /// The key.
    pub off: bool,
}

impl Grip {
    /// What that does to the loader at `r`, with `aim` the fold he has asked so far.
    fn hands(self, r: &Reading, aim: &mut f64, h: f64) -> Hands {
        *aim = (*aim + TURNS * self.turn.clamp(-1.0, 1.0) * h).clamp(r.fold - LEADS, r.fold + LEADS).clamp(-FOLD, FOLD);
        let digs = self.drive > 0.0 && r.arms < ARM_RANGE[0] + 0.05;
        let [slow, fast] = GOES;
        let works = self.arms.abs().max(self.bucket.abs()) > 0.0;
        Hands {
            speed: (self.drive.abs() > 0.05).then_some(self.drive.clamp(-1.0, 1.0) * if digs { slow } else { fast }),
            revs: if works && self.drive.abs() <= 0.05 { REVS } else { 0.0 },
            fold: *aim,
            levers: [self.arms, self.bucket],
            group: if digs { 0 } else { 3 },
            ride: self.arms.abs() < 0.05 && !digs && r.speed.abs() > RIDES,
            locked: digs,
            parks: self.parks,
            off: self.off,
        }
    }
}

/// What a loader shows the scene that reads it, and the hands of a person who has it.
#[derive(Debug)]
struct Gauge {
    bodies: Bodies,
    shafts: Vec<BodyId>,
    reading: Mutex<Reading>,
    grip: Mutex<Option<Grip>>,
}

/// What the truck that a loader loads shows the scene that reads it: its bodies, its panel and what its driver is at.
#[derive(Debug, Default)]
pub struct Truck(Mutex<Option<Shown>>);

/// See [`Truck`].
type Shown = (Parts, Panel, crate::traction::hauler::Leg);

impl Truck {
    /// It shows this from now on.
    pub(crate) fn set(&self, shown: Shown) {
        *self.0.lock().unwrap_or_else(PoisonError::into_inner) = Some(shown);
    }

    /// What it shows.
    #[must_use]
    pub fn read(&self) -> Option<Shown> {
        self.0.lock().unwrap_or_else(PoisonError::into_inner).clone()
    }
}

/// The cabs of a site's loaders, and the truck that they load, where there is one.
#[derive(Clone, Debug, Default)]
pub struct Cabs(Vec<Arc<Gauge>>, Option<Arc<Truck>>);

impl Cabs {
    /// The cabs of these loaders.
    pub(crate) fn of<'a>(each: impl IntoIterator<Item = &'a Worker>) -> Self {
        Self(each.into_iter().map(|w| Arc::clone(&w.gauge)).collect(), None)
    }

    /// The same, loading `truck`.
    pub(crate) fn beside(self, truck: Arc<Truck>) -> Self {
        Self(self.0, Some(truck))
    }

    /// The truck that they load, as it shows itself.
    #[must_use]
    pub fn truck(&self) -> Option<(Parts, Panel, crate::traction::hauler::Leg)> {
        self.1.as_ref()?.read()
    }

    /// Each loader's instruments after the last step.
    #[must_use]
    pub fn readings(&self) -> Vec<Reading> {
        self.0.iter().map(|g| *g.reading.lock().unwrap_or_else(PoisonError::into_inner)).collect()
    }

    /// Loader `k` put in a person's hands, or given back to its driver with `None`.
    pub fn take(&self, k: usize, grip: Option<Grip>) {
        if let Some(g) = self.0.get(k) {
            *g.grip.lock().unwrap_or_else(PoisonError::into_inner) = grip;
        }
    }

    /// What a person who has loader `k` does with it.
    #[must_use]
    pub fn grip(&self, k: usize) -> Option<Grip> {
        self.0.get(k).and_then(|g| *g.grip.lock().unwrap_or_else(PoisonError::into_inner))
    }

    /// Whether a person has loader `k`.
    #[must_use]
    pub fn taken(&self, k: usize) -> bool {
        self.grip(k).is_some()
    }

    /// Each loader's bodies and those of the shafts inside it, for a drawing.
    pub fn bodies(&self) -> impl Iterator<Item = (Bodies, &[BodyId])> {
        self.0.iter().map(|g| (g.bodies, g.shafts.as_slice()))
    }
}

/// A loader at work.
pub struct Worker {
    /// The machine.
    pub loader: Loader,
    /// Its driver.
    pub driver: Driver,
    gauge: Arc<Gauge>,
    /// The fold a person has asked, rad, and whether one had it a step ago.
    aim: f64,
    taken: bool,
    /// The truck he tips into, where he does and not on the ground: how far down the tip's arm its middle line lies, m, once it stands there.
    truck: Option<Option<f64>>,
    /// The way he goes back and forth on, where he does that and loads nothing.
    shuttle: Option<Shuttle>,
}

impl Worker {
    /// `loader` with its driver in it.
    #[must_use]
    pub fn new(loader: Loader, world: &World) -> Self {
        let gauge = Arc::new(Gauge {
            bodies: loader.frame.bodies,
            shafts: loader.shafts(world),
            reading: Mutex::new(loader.read(world)),
            grip: Mutex::new(None),
        });
        Self { loader, driver: Driver::default(), gauge, aim: 0.0, taken: false, truck: None, shuttle: None }
    }

    /// The same, going back and forth on `shuttle` with nothing to load.
    #[must_use]
    pub fn shuttling(self, shuttle: Shuttle) -> Self {
        Self { shuttle: Some(shuttle), ..self }
    }

    /// He tips into a truck from now on, whose middle line lies `down` the tip's arm, m, or that is still to come.
    pub const fn truck(&mut self, down: Option<f64>) {
        self.truck = Some(down);
    }

    /// Whoever has it says what it does over the coming step, `h` long.
    fn steer(&mut self, world: &World, ground: &Ground, h: f64) {
        let r = self.loader.read(world);
        let grip = *self.gauge.grip.lock().unwrap_or_else(PoisonError::into_inner);
        let hands = if let Some(grip) = grip {
            if !self.taken {
                self.aim = r.fold;
            }
            grip.hands(&r, &mut self.aim, h)
        } else {
            if self.taken {
                self.driver.comes_back();
            }
            let Some(front) = world.pose(self.loader.frame.bodies.front) else { return };
            if let Some(s) = &mut self.shuttle {
                self.taken = false;
                self.loader.take(s.drive(front, &r));
                return;
            }
            // Only on his way there does he look at the tip.
            let looks = matches!(self.driver.leg, Leg::Over | Leg::Onto);
            let over = |x: f64, z: f64| ground.surface(CellPos::under(Meters::new(x), Meters::new(z))) > HEAP;
            let at = match self.truck {
                Some(down) => Tip::Truck(down),
                None => Tip::Heap(if looks { toe(over) } else { None }),
            };
            self.driver.drive(front, &r, at, h)
        };
        self.taken = grip.is_some();
        self.loader.take(hands);
    }
}

impl Machine for Worker {
    fn paved(&mut self, world: &mut World, laid: &Laid) {
        self.loader.paved(world, laid);
    }

    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let h = world.settings().step.value();
        self.steer(world, ground, h);
        self.loader.prepare(world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        self.loader.commits(world, ground, out);
        *self.gauge.reading.lock().unwrap_or_else(PoisonError::into_inner) = self.loader.read(world);
    }

    fn fill(&mut self, world: &mut World, id: u32, soil: &mut Ledger) -> bool {
        id == self.loader.dug().id() && self.loader.bucket().fill(world, soil)
    }

    fn carried(&self) -> Ledger {
        *self.loader.dug().load().soil()
    }

    fn bucket(&mut self) -> Option<&mut Bucket> {
        Some(self.loader.bucket())
    }

    fn place(&self, world: &World) -> Option<(Meters, Meters)> {
        let DVec3 { x, z, .. } = world.pose(self.loader.frame.bodies.front)?.position;
        Some((Meters::new(x), Meters::new(z)))
    }

    fn show(&self, _: &World, _: &mut crate::seen::Moving) {}

    fn describe(&self) -> String {
        if self.shuttle.is_some() {
            return "a loader, back and forth".to_owned();
        }
        let load = self.loader.dug().load().soil().mass().value();
        format!(
            "leg {:?}, {} bucketfuls tipped, {:.1} t in the bucket",
            self.driver.leg,
            self.driver.tipped,
            1e-3 * load
        )
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(&(self.loader.save()?, self.driver, self.aim, self.taken, self.shuttle), "a loader's driver")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        type Saved = (Vec<u8>, Driver, f64, bool, Option<Shuttle>);
        let (loader, driver, aim, taken, shuttle): Saved = part::read(bytes, "a loader's driver")?;
        self.loader.load(&loader)?;
        (self.driver, self.aim, self.taken, self.shuttle) = (driver, aim, taken, shuttle);
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.u64(u64::from(self.driver.tipped));
        h.f64(self.driver.since());
        h.f64(self.aim);
        h.f64(self.loader.dug().load().soil().mass().value());
    }
}
