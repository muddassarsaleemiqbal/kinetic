//! The road train while it is simulated: its train, its hydraulics and its harness, each on a cadence of its own; and
//! what is kept of it while it is not.

use kn_lod_core::SimLod;
use kn_lod_net::Cadence;
use kn_math::DVec3;
use kn_physics::World;
use kn_units::Seconds;

use super::Size;
use super::road::ticks;
use crate::hash::Hasher;
use crate::implicit::scene::{ImplicitIsland, ParkedRig, SavedIsland};
use crate::rng::Rng;
use crate::scenes::harness::Harness;
use crate::scenes::vehicle::train::{Left, Parked, Tow, WHEEL};
use crate::{Coupled, Stage};

/// A master tick, s.
const TICK: f64 = 1.0 / 240.0;
/// The hydraulics are at rest once nothing in them moves faster than this, m/s or rad/s, for this many ticks.
const STILL: (f64, u64) = (2e-3, 240);
/// The long steps the harness's time away is taken in.
const CATCH_UP: u32 = 8;

/// The vehicle simulated.
pub(super) struct Near {
    train: ImplicitIsland,
    rig: ImplicitIsland,
    stage: Stage,
    harness: Harness,
    rolls: Cadence,
    wires: Cadence,
    /// The tick its machinery was set to work at, if it is at work.
    works: Option<u64>,
    /// Since when its hydraulics have been still, and whether they are left alone for it.
    still: (Option<u64>, bool),
}

/// The vehicle while it is far.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Away {
    pub(super) train: Parked,
    rig: ParkedRig,
    wires: Vec<u8>,
    switching: Rng,
    /// The tick it was put away at, and the distance it had run then.
    pub(super) since: u64,
    pub(super) run: f64,
}

impl Away {
    /// Its size, bytes.
    pub(super) fn bytes(&self) -> usize {
        self.train.bytes() + self.rig.bytes() + self.wires.len()
    }
}

/// A save of [`Near`].
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct NearSave {
    islands: [SavedIsland; 2],
    wires: Vec<u8>,
    switching: Rng,
    cadences: [Cadence; 2],
    works: Option<u64>,
    still: (Option<u64>, bool),
}

/// The harness on a stage of its own.
fn harness(size: Size, seed: u64) -> (Stage, Harness) {
    let mut stage = Stage::new(World::new(kn_physics::Settings::default()));
    let harness = Harness::zoned(&mut stage, size.zones, seed, kn_net::Settings::default());
    (stage, harness)
}

/// The master ticks between a tier's steps.
fn divisor(tier: SimLod) -> u64 {
    u64::from(tier.divisor().unwrap_or(1))
}

impl Near {
    /// The vehicle of `size` as designed, laid down whole at LOD2 with no frames, standing at the start of its own road
    /// at tick `now`; its train settled on the ground.
    pub(super) fn new(size: Size, seed: u64, (key, now): (u64, u64)) -> Option<Self> {
        let train = ImplicitIsland::lay_train((1, size.wagons), DVec3::ZERO, 1, false)?;
        let rig = ImplicitIsland::build_hydraulics(DVec3::ZERO, size.rigs, seed, 1)?;
        let (stage, harness) = harness(size, seed);
        let of = |tier| Cadence::new(divisor(tier), key, now);
        let (rolls, wires) = (of(SimLod::Lumped), of(SimLod::Lumped));
        Some(Self { train, rig, stage, harness, rolls, wires, works: None, still: (Some(now), true) })
    }

    /// The vehicle `away` tells of, made again to be taken up at tick `now`: its harness steps through the time it was
    /// away in a few long steps, so its batteries have given what its lamps and motors drew.
    pub(super) fn back(size: Size, seed: u64, (key, now): (u64, u64), away: &Away) -> Result<Self, String> {
        let mut near = Self::new(size, seed, (key, now)).ok_or("a vehicle that cannot be laid down")?;
        let (train, solver) = near.train.train_mut().ok_or("no train")?;
        train.unpark(solver, away.train.clone());
        near.rig.unpark_rig(away.rig.clone())?;
        *near.harness.switching() = away.switching.clone();
        let net = near.stage.nets.first_mut().ok_or("no harness")?;
        net.net.take_out(&away.wires).map_err(|e| format!("taking the harness out: {e}"))?;
        let gone = ticks(now.saturating_sub(away.since)) * TICK;
        for _ in 0..CATCH_UP {
            wired(net, gone / f64::from(CATCH_UP));
        }
        Ok(near)
    }

    /// Puts it away at tick `now`, `run` metres on its odometer: what is kept, and the pieces it leaves behind.
    pub(super) fn away(&self, now: u64, run: f64) -> Result<(Away, Vec<Left>), String> {
        let (parked, left) = self.train.train().map(|t| t.park(self.train.solver())).ok_or("no train to put away")?;
        let net = self.stage.nets.first().ok_or("no harness")?;
        let wires = net.net.put_away().map_err(|e| format!("putting the harness away: {e}"))?;
        let away = Away {
            train: parked,
            rig: self.rig.park_rig()?,
            wires,
            switching: self.harness.at().clone(),
            since: now,
            run,
        };
        Ok((away, left))
    }

    /// Sets it rolling at `speed` from tick `now` on, its wheels turned on over `run` metres since it was put away.
    pub(super) fn roll(&mut self, (key, now): (u64, u64), speed: f64, run: f64) {
        self.rolls = Cadence::new(divisor(SimLod::Lumped), key, now);
        self.train.roll(speed, run / WHEEL.0, WHEEL.0);
    }

    /// The ticks after `from` up to `to`, its three parts side by side: they touch nothing of one another's.
    pub(super) fn go(&mut self, from: u64, to: u64) {
        let Self { train, rig, stage, harness, rolls, wires, works, still } = self;
        let works = *works;
        let roll = || {
            for tick in from + 1..=to {
                if let Some(n) = rolls.due(tick) {
                    train.set_step(ticks(n) * TICK);
                    train.go_at(0.0, tick);
                    rolls.stepped(tick);
                }
            }
        };
        let pump = || {
            for tick in from + 1..=to {
                if still.1 && works.is_none() {
                    continue;
                }
                rig.go_at(works.map_or(0.0, |w| ticks(tick - w) * TICK), tick);
                rested(still, works.is_none() && rig.liveliest() < STILL.0, tick);
            }
        };
        let wire = || {
            for tick in from + 1..=to {
                let Some(n) = wires.due(tick) else { continue };
                if works.is_some() {
                    crate::Part::control(harness, stage, 0.0, tick);
                }
                if let Some(net) = stage.nets.first_mut() {
                    wired(net, ticks(n) * TICK);
                }
                wires.stepped(tick);
            }
        };
        rayon::join(roll, || rayon::join(pump, wire));
    }

    /// Sets its machinery to work at tick `now`, or to rest.
    pub(super) fn work(&mut self, now: Option<u64>) {
        self.works = now;
        self.still = (None, false);
    }

    /// Whether its hydraulics are at rest, so that it can be put away.
    pub(super) const fn at_rest(&self) -> bool {
        self.still.1 && self.works.is_none()
    }

    /// Steps it at `tier`'s rates from tick `now` on, first catching up what a coarser rate had left behind.
    pub(super) fn pace(&mut self, tier: SimLod, key: u64, now: u64) {
        if let Some(n) = self.rolls.set_divisor(divisor(tier), key, now) {
            self.train.set_step(ticks(n) * TICK);
            self.train.go_at(0.0, now);
            self.rolls.stepped(now);
        }
        if let Some(n) = self.wires.set_divisor(divisor(tier), key, now) {
            if let Some(net) = self.stage.nets.first_mut() {
                wired(net, ticks(n) * TICK);
            }
            self.wires.stepped(now);
        }
    }

    /// Its train's island.
    pub(super) const fn train(&self) -> &ImplicitIsland {
        &self.train
    }

    /// Its train's island.
    pub(super) const fn train_mut(&mut self) -> &mut ImplicitIsland {
        &mut self.train
    }

    /// Where its lead wagon is along its own road at tick `now`, m, and how fast it goes, m/s: carried on at its speed
    /// from its last step, which at a coarser tier may be some ticks back.
    pub(super) fn place(&self, now: u64) -> (f64, f64) {
        let lead = self.train.train().map_or(0, crate::scenes::vehicle::train::Train::lead);
        let speed = self.train.train_speed();
        let on = speed * ticks(now.saturating_sub(self.rolls.last())) * TICK;
        (self.train.solver().body_pose(lead).0.x + on, speed)
    }

    /// What moves its train until its driver's next step.
    pub(super) fn tow(&mut self, tow: Tow) {
        if let Some((train, _)) = self.train.train_mut() {
            train.set_tow(tow);
        }
    }

    /// Its batteries' charge, C, its fuses blown, and its oil, m³.
    pub(super) fn holds(&self) -> (f64, usize) {
        let charge = self.stage.nets.first().map_or(0.0, |c| self.harness.charge(&c.net));
        (charge, self.harness.blown(&self.stage))
    }

    /// Its solves that failed or did not settle.
    pub(super) fn faults(&self) -> (u32, u32) {
        let (a, b) = self.stage.solve_faults();
        let c = self.rig.coupled();
        (a + c.failures, b + c.unconverged)
    }

    /// Its state's hash.
    pub(super) fn hash_into(&self, h: &mut Hasher) {
        h.u64(self.train.bodies_hash());
        h.u64(self.rig.bodies_hash());
        h.network(&self.rig.coupled().net);
        self.stage.hash_into(h);
    }

    /// Its save.
    pub(super) fn save(&self) -> Result<NearSave, String> {
        let net = self.stage.nets.first().ok_or("no harness")?;
        Ok(NearSave {
            islands: [self.train.saved()?, self.rig.saved()?],
            wires: net.net.save().map_err(|e| format!("saving the harness: {e}"))?,
            switching: self.harness.at().clone(),
            cadences: [self.rolls, self.wires],
            works: self.works,
            still: self.still,
        })
    }

    /// The vehicle a save tells of.
    pub(super) fn load(size: Size, seed: u64, save: NearSave) -> Result<Self, String> {
        let mut near = Self::new(size, seed, (0, 0)).ok_or("a vehicle that cannot be laid down")?;
        let [train, rig] = save.islands;
        near.train.set_saved(train)?;
        near.rig.set_saved(rig)?;
        let net = near.stage.nets.first_mut().ok_or("no harness")?;
        net.net.load(&save.wires).map_err(|e| format!("reading the harness: {e}"))?;
        *near.harness.switching() = save.switching;
        [near.rolls, near.wires] = save.cadences;
        (near.works, near.still) = (save.works, save.still);
        Ok(near)
    }
}

/// Notes at `tick` whether the hydraulics move, and leaves them alone once they have been still long enough.
fn rested(still: &mut (Option<u64>, bool), quiet: bool, tick: u64) {
    let since = still.0.filter(|_| quiet).unwrap_or(tick);
    *still = (quiet.then_some(since), quiet && tick - since >= STILL.1);
}

/// One step of `dt` seconds of a network with no machine on it.
fn wired(net: &mut Coupled<f64>, dt: f64) {
    if dt > 0.0 && net.solve(Seconds::new(dt).value()) {
        net.commit();
    }
}
