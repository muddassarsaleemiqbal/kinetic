//! One road train and its tier: built and torn down as its tier changes, its heavy parts always made and dropped off
//! the simulation's thread (`docs/design/lod.md` §4.2).

use std::sync::Arc;

use kn_lod_core::{PinMask, SimEntityId, SimLod};
use kn_lod_manager::{Inputs, PrepKind, Seen};
use kn_lod_systems::StatAgent;
use kn_math::DVec3;
use kn_units::Meters;

use super::Size;
use super::near::{Away, Near, NearSave};
use super::road::{Order, Road};
use crate::hash::Hasher;
use crate::implicit::scene::ImplicitIsland;
use crate::scenes::vehicle::train::{Framework, Left, Parked};

/// What the preparation pool builds.
pub(super) enum Built {
    /// The vehicle made again from what was kept of it.
    Near(Box<Near>),
    /// Its welds' frames.
    Framework(Box<Framework>),
    /// Nothing, for the reason given.
    Failed(String),
}

/// A build's work.
pub(super) type Work = Box<dyn FnOnce() -> Built + Send>;

/// One road train.
pub(super) struct Vehicle {
    pub(super) id: SimEntityId,
    size: Size,
    seed: u64,
    road: Road,
    tier: SimLod,
    near: Option<Box<Near>>,
    /// The road position its bodies' own road starts at, m.
    base: f64,
    away: Option<Arc<Away>>,
    /// What has been built for its next finer tier and not used yet.
    ready: Ready,
    /// The tick the build under way is to be taken up at.
    due: u64,
    /// Pieces it left lying on the road.
    left: Vec<Left>,
    /// What went wrong, if anything did.
    pub(super) wrong: Option<String>,
}

/// What stands ready.
#[derive(Default)]
struct Ready {
    near: Option<Box<Near>>,
    framework: Option<Box<Framework>>,
}

/// A save of a vehicle.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct VehicleSave {
    agent: StatAgent,
    order: Order,
    tier: SimLod,
    near: [Option<NearSave>; 2],
    base: f64,
    away: Option<Away>,
    framework: bool,
    due: u64,
    left: Vec<Left>,
    wrong: Option<String>,
}

/// Drops `heavy` on a thread of its own: freeing a hundred megabytes in ten thousand pieces takes milliseconds.
fn drop_apart(heavy: impl Send + 'static) {
    drop(std::thread::spawn(move || drop(heavy)));
}

/// `x` metres as whole millimetres, for any `x` under a million kilometres: added to 3·2⁵¹, a number's bits step by
/// one a whole.
pub(super) fn millimetres(x: f64) -> i64 {
    const HALF: f64 = 6_755_399_441_055_744.0;
    let shifted = kn_math::det::clamp(x * 1e3, -1e12, 1e12) + HALF;
    i64::try_from(shifted.to_bits()).unwrap_or(0) - i64::try_from(HALF.to_bits()).unwrap_or(0)
}

impl Vehicle {
    /// Vehicle `k` of `size`, `at` metres along the road and far away.
    pub(super) fn new(k: u64, size: Size, at: f64) -> Option<Self> {
        let (id, seed) = (4 * k, 0x5EED + k);
        let near = Near::new(size, seed, (id, 0))?;
        let mass = near.train().train()?.mass();
        let (away, _) = near.away(0, 0.0).ok()?;
        // Four wheels of fifteen 7.85 kg parts to a wagon.
        let wheels = 60.0 * 7.85 * f64::from(u32::try_from(size.wagons).ok()?);
        let road = Road::new(u32::try_from(id).ok()?, (mass, wheels), at)?;
        Some(Self {
            id: SimEntityId(id),
            size,
            seed,
            road,
            tier: SimLod::Statistical,
            near: None,
            base: 0.0,
            away: Some(Arc::new(away)),
            ready: Ready::default(),
            due: 0,
            left: Vec::new(),
            wrong: None,
        })
    }

    /// Its tier.
    pub(super) const fn tier(&self) -> SimLod {
        self.tier
    }

    /// Its bodies and networks, when it has any.
    pub(super) fn near(&self) -> Option<&Near> {
        self.near.as_deref()
    }

    /// Its road state, and the pieces it has left on it.
    pub(super) fn agent(&self) -> Option<StatAgent> {
        self.road.agent()
    }

    /// The pieces it left on the road.
    pub(super) fn left(&self) -> &[Left] {
        &self.left
    }

    /// Its train as it was put away, while it is far.
    pub(super) fn parked(&self) -> Option<&Parked> {
        self.away.as_deref().filter(|_| self.near.is_none()).map(|a| &a.train)
    }

    /// What is kept of it now, bytes, while it is far.
    pub(super) fn kept(&self) -> usize {
        self.away.as_deref().map_or(0, Away::bytes)
    }

    /// Where its lead wagon is on the road, m, and its speed, m/s, at tick `now`.
    pub(super) fn place(&self, now: u64) -> (f64, f64) {
        match &self.near {
            Some(n) => {
                let (x, v) = n.place(now);
                (self.base + x, v)
            }
            None => self.road.place(now),
        }
    }

    /// Tells its driver `order`.
    pub(super) const fn order(&mut self, order: Order) {
        self.road.order = order;
    }

    /// Sets its machinery to work at tick `now`, or to rest.
    pub(super) fn work(&mut self, now: Option<u64>) {
        if let Some(n) = &mut self.near {
            n.work(now);
        }
    }

    /// What is done to its train by hand.
    pub(super) fn train(&mut self) -> Option<&mut ImplicitIsland> {
        self.near.as_deref_mut().map(Near::train_mut)
    }

    /// The ticks after `from` up to `to`, and its driver's step if it falls on `to`.
    pub(super) fn go(&mut self, from: u64, to: u64) {
        if let Some(n) = &mut self.near {
            n.go(from, to);
        }
        if !self.road.due(to) {
            return;
        }
        let at = self.place(to);
        match &mut self.near {
            Some(n) => n.tow(self.road.drive_near(to, at)),
            None => self.road.drive_far(to),
        }
    }

    /// What the manager is told of it: `gap` metres of road from the player, closing at `closing` m/s, the player
    /// `aboard` it or not.
    pub(super) fn inputs(&self, gap: f64, closing: f64, aboard: bool) -> (SimEntityId, Inputs) {
        let radius = 3_750 * u64::try_from(self.size.wagons).unwrap_or(1);
        let seen = Seen {
            position: [millimetres(gap), 0, 0],
            radius,
            closing: millimetres(closing),
            in_frustum: true,
            working: false,
        };
        let pins = if aboard { PinMask::PLAYER_OCCUPIED } else { PinMask::NONE };
        let route = self.near.as_ref().is_none_or(|n| n.at_rest());
        (self.id, Inputs { seen, pins, route, asleep: false })
    }

    /// The build of its `tier`'s heavy data, asked for at tick `now`.
    pub(super) fn build(&mut self, tier: SimLod, now: u64) -> (PrepKind, Work) {
        self.due = now + PrepKind::Monster.delay();
        (PrepKind::Monster, self.build_again(tier))
    }

    /// The build under way, as it was asked for.
    pub(super) fn build_again(&self, tier: SimLod) -> Work {
        let failed = |why: &str| -> Work {
            let why = why.to_owned();
            Box::new(move || Built::Failed(why))
        };
        if tier == SimLod::Lumped {
            let Some(away) = self.away.clone() else { return failed("nothing kept to build from") };
            let (size, seed, key, due) = (self.size, self.seed, self.id.0, self.due);
            return Box::new(move || match Near::back(size, seed, (key, due), &away) {
                Ok(near) => Built::Near(Box::new(near)),
                Err(e) => Built::Failed(e),
            });
        }
        match self.near.as_ref().and_then(|n| n.train().train()) {
            Some(train) => {
                let work = train.framework();
                Box::new(move || Built::Framework(Box::new(work())))
            }
            None => failed("no train to build frames for"),
        }
    }

    /// Takes a finished build up.
    pub(super) fn take(&mut self, built: Option<Built>) {
        match built {
            Some(Built::Near(near)) => self.ready.near = Some(near),
            Some(Built::Framework(f)) => self.ready.framework = Some(f),
            Some(Built::Failed(why)) => self.wrong = Some(why),
            None => self.wrong = Some("a build failed".to_owned()),
        }
    }

    /// Lets go what was built for it and never used.
    pub(super) fn drop_built(&mut self) {
        self.ready = Ready::default();
    }

    /// Changes its tier at tick `now`, a tier at a time.
    pub(super) fn change(&mut self, to: SimLod, now: u64) {
        while self.tier != to && self.wrong.is_none() {
            let next = if to < self.tier { self.tier.finer() } else { self.tier.coarser() };
            let Some(next) = next else { return };
            if let Err(why) = if next < self.tier { self.promote(next, now) } else { self.demote(next, now) } {
                self.wrong = Some(why);
            }
        }
    }

    /// One tier finer.
    fn promote(&mut self, next: SimLod, now: u64) -> Result<(), String> {
        if next == SimLod::Lumped {
            let mut near = self.ready.near.take().ok_or("asked near before it was built")?;
            let (at, v) = self.road.place(now);
            let a = self.road.agent().ok_or("no vehicle on the road")?;
            let run = self.away.as_ref().map_or(0.0, |away| a.odometer.value() + (at - a.at.value()) - away.run);
            near.roll((self.id.0, now), v, run);
            (self.base, self.near) = (at - near.place(now).0, Some(near));
            self.settle(now);
            if let Some(away) = self.away.take() {
                drop_apart(away);
            }
        }
        let framework = self.ready.framework.take();
        let near = self.near.as_mut().ok_or("no bodies at a near tier")?;
        near.pace(next, self.id.0, now);
        if next == SimLod::Reduced {
            let framework = framework.ok_or("asked near before its frames were built")?;
            let (train, _) = near.train_mut().train_mut().ok_or("no train")?;
            train.take_framework(*framework);
        }
        self.tier = next;
        Ok(())
    }

    /// One tier coarser.
    fn demote(&mut self, next: SimLod, now: u64) -> Result<(), String> {
        let near = self.near.as_mut().ok_or("no bodies at a near tier")?;
        near.pace(next, self.id.0, now);
        if next == SimLod::Lumped
            && let Some((train, _)) = near.train_mut().train_mut()
        {
            drop_apart(train.drop_framework());
        }
        if next == SimLod::Statistical {
            self.settle(now);
            let run = self.road.agent().map_or(0.0, |a| a.odometer.value());
            let (away, left) = self.near.as_ref().ok_or("no bodies")?.away(now, run)?;
            self.left.extend(left.into_iter().map(|mut l| {
                l.state.at += DVec3::X * self.base;
                l
            }));
            self.away = Some(Arc::new(away));
            if let Some(near) = self.near.take() {
                drop_apart(near);
            }
        }
        self.tier = next;
        Ok(())
    }

    /// Brings its road state to where its bodies are at tick `now`.
    fn settle(&mut self, now: u64) {
        let (at, v) = self.place(now);
        if let Some(a) = self.road.agent() {
            let run = super::road::ahead(at - a.at.value());
            let speed = kn_units::MetersPerSecond::new(v.max(0.0));
            let odometer = Meters::new(a.odometer.value() + run);
            self.road.put(StatAgent { at: Meters::new(at), speed, odometer, last: now, ..a });
        }
    }

    /// Mixes its state in.
    pub(super) fn hash_into(&self, h: &mut Hasher) {
        h.u64(u64::try_from(self.tier.index()).unwrap_or(0));
        if let Some(a) = self.road.agent() {
            for x in [a.at.value(), a.speed.value(), a.fuel.value(), a.charge.value(), a.odometer.value()] {
                h.f64(x);
            }
        }
        h.f64(self.base);
        for n in [&self.near, &self.ready.near].into_iter().flatten() {
            n.hash_into(h);
        }
        for l in &self.left {
            h.vec(l.state.at);
        }
        h.u64(u64::from(self.ready.framework.is_some()));
    }

    /// Its save.
    pub(super) fn save(&self) -> Result<VehicleSave, String> {
        let near = |n: &Option<Box<Near>>| n.as_ref().map(|n| n.save()).transpose();
        Ok(VehicleSave {
            agent: self.road.agent().ok_or("no vehicle on the road")?,
            order: self.road.order,
            tier: self.tier,
            near: [near(&self.near)?, near(&self.ready.near)?],
            base: self.base,
            away: self.away.as_deref().cloned(),
            framework: self.ready.framework.is_some(),
            due: self.due,
            left: self.left.clone(),
            wrong: self.wrong.clone(),
        })
    }

    /// Goes back to a save.
    pub(super) fn load(&mut self, save: VehicleSave) -> Result<(), String> {
        if !self.road.put(save.agent) {
            return Err("the save has another vehicle".to_owned());
        }
        let near = |n: Option<NearSave>| n.map(|n| Near::load(self.size, self.seed, n).map(Box::new)).transpose();
        let [at, ready] = save.near;
        (self.near, self.ready) = (near(at)?, Ready { near: near(ready)?, framework: None });
        (self.road.order, self.tier, self.base, self.due) = (save.order, save.tier, save.base, save.due);
        (self.away, self.left, self.wrong) = (save.away.map(Arc::new), save.left, save.wrong);
        if save.framework
            && let Built::Framework(f) = self.build_again(SimLod::Reduced)()
        {
            self.ready.framework = Some(f);
        }
        Ok(())
    }
}

/// A build for no vehicle.
pub(super) fn nothing() -> Work {
    Box::new(|| Built::Failed("a build for no vehicle".to_owned()))
}

/// `work` with the time it takes, s.
pub(super) fn timed(work: Work) -> Box<dyn FnOnce() -> (Built, f64) + Send> {
    Box::new(move || {
        let start = std::time::Instant::now();
        let built = work();
        (built, start.elapsed().as_secs_f64())
    })
}
