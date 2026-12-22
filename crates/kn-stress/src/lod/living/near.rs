//! One of the town's cars come near: its body, whole or as its reduced tree, its engine where it is nearest, and what
//! changing from one to the next does.

use std::sync::Arc;

use kn_couple_lod::Running;
use kn_lod_core::SimLod;
use kn_lod_mech::Pace;
use kn_lod_systems::{Archetype, Drawn, StatAgent};
use kn_math::DVec3;
use kn_units::{Kelvin, Kilograms, Meters, MetersPerSecond};

use super::streets::Street;
use crate::lod::{Car, Hills, Power, Standing, run_up};
use crate::save::part;

/// What an off-thread build gives.
pub(super) enum Built {
    /// A car standing as its reduced tree, to be set down. `None` if it could not be made.
    Car(Option<Box<Car>>),
    /// An engine run up. `None` if it cannot give what was asked.
    Engine(Option<Box<Running>>),
}

impl Built {
    /// A car, reduced.
    pub(super) fn car(standing: &Standing) -> Self {
        let car = standing.car().and_then(|mut car| car.reduce().ok().map(|_| Box::new(car)));
        Self::Car(car)
    }

    /// The engine of a car of `kind` going as `agent` does under what `drawn` asks.
    pub(super) fn engine(kind: &Arc<Archetype>, agent: &StatAgent, drawn: &Drawn) -> Self {
        Self::Engine(run_up(kind, agent, drawn).map(Box::new))
    }
}

/// A car near by.
pub(super) struct Near {
    /// Its street and its number there.
    pub(super) street: usize,
    pub(super) k: usize,
    pub(super) car: Car,
    power: Option<Power>,
    /// Its engine, run up or taken out, while its map drives it.
    spare: Option<Running>,
    /// What its driver asks over the coming step, and what it did over the last: how far it went, and its speed.
    pub(super) drawn: Drawn,
    went: (f64, f64),
    /// Its own clock: LOD1 is stepped at 60 Hz and LOD2 at 30.
    pace: Pace,
    /// Whether it steps now.
    pub(super) steps: bool,
    /// Whether every tyre's rows were set and every change went through.
    pub(super) fine: bool,
}

/// What changing a car's tier moved.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Jump {
    /// Its frame, m.
    pub place: f64,
    /// Its speed, m/s.
    pub speed: f64,
}

/// The ticks between a tier's steps.
fn rate(tier: SimLod) -> u32 {
    match tier {
        SimLod::Full => 1,
        SimLod::Reduced => 4,
        _ => 8,
    }
}

impl Near {
    /// `car`, a reduced one off the pool, set down where agent `a`, number `k` of `street`, is. `None` if it cannot be.
    pub(super) fn arrive(
        (standing, mut car): (&Standing, Car),
        (street, k): (usize, usize),
        road: &Hills,
        (id, a): (u64, &StatAgent),
    ) -> Option<Self> {
        let mut pace = Pace::new(id, a.last);
        pace.every(rate(SimLod::Lumped));
        standing.set_down(&mut car, road, a.at, a.speed).then(|| Self {
            street,
            k,
            car,
            power: None,
            spare: None,
            drawn: Drawn::default(),
            went: (0.0, a.speed.value()),
            pace,
            steps: false,
            fine: true,
        })
    }

    /// Takes up an engine run up for it.
    pub(super) fn take(&mut self, engine: Option<Running>) {
        self.spare = engine;
    }

    /// Whether a step falls due at tick `now`, and its world ready for it. `all` asks for one whatever its rate: before its
    /// tier changes.
    pub(super) fn due(&mut self, now: u64, all: bool) -> bool {
        let h = if all { self.pace.catch_up(now) } else { self.pace.due(now) };
        h.is_some_and(|h| self.car.world.set_step(h))
    }

    /// Changes it from `from` to the tier beside it, `to`; `kind` is what it is and `a` its books.
    pub(super) fn change(&mut self, (from, to): (SimLod, SimLod), kind: &Archetype, a: &StatAgent) -> Jump {
        let (was, v, _) = self.car.motion();
        match (from, to) {
            (SimLod::Lumped, SimLod::Reduced) => self.fine &= self.car.restore().is_ok(),
            (SimLod::Reduced, SimLod::Lumped) => {
                self.spare = None;
                self.fine &= self.car.reduce().is_ok();
            }
            (SimLod::Reduced, SimLod::Full) => {
                let run = self.spare.take().or_else(|| run_up(kind, a, &self.drawn));
                self.power = run.and_then(|run| Power::fit(&mut self.car, kind, run, (a, &self.drawn)));
                self.fine &= self.power.is_some();
            }
            (SimLod::Full, SimLod::Reduced) => self.spare = self.power.take().map(|p| p.take_out(&mut self.car)),
            _ => {}
        }
        self.pace.every(rate(to));
        let (now, u, _) = self.car.motion();
        Jump { place: (now.position - was.position).length(), speed: (u - v).length() }
    }

    /// One step on `road`, as its driver has asked.
    pub(super) fn step(&mut self, road: &Hills, kind: &Archetype) {
        let (from, v, _) = self.car.motion();
        let drag = v.normalize_or(DVec3::X) * -self.drawn.drag.value();
        self.car.world.apply_force(self.car.frame, drag, from.position);
        self.fine &= match &mut self.power {
            Some(p) => self.car.driven(road, p, kind, &self.drawn),
            None => self.car.step(road, self.drawn.torque.value() / 4.0),
        };
        let (to, v, _) = self.car.motion();
        self.went = (to.position.x - from.position.x, v.length());
    }

    /// Its statistical twin told what it did.
    pub(super) fn tell(&self, street: &mut Street) {
        let (run, speed) = self.went;
        if let Some(p) = &self.power {
            let (fuel, coolant): (Kilograms, Kelvin) = p.left();
            street.traffic.keep(self.k, fuel, coolant);
        }
        street.traffic.follow(self.k, Meters::new(run), MetersPerSecond::new(speed));
    }

    /// It as bytes.
    pub(super) fn save(&self) -> Result<Vec<u8>, String> {
        let power = self.power.as_ref().map(Power::save).transpose()?;
        let books = (&self.drawn, self.went, self.pace, self.fine);
        let kept = ((self.street, self.k), self.car.save()?, power, &self.spare, books);
        part::write(&kept, "a near car")
    }

    /// The one [`Near::save`] wrote, a copy of `standing`; `kind` gives what the car of a street and number is.
    pub(super) fn read<'a>(
        bytes: &[u8],
        standing: &Standing,
        kind: impl Fn(usize, usize) -> Option<&'a Archetype>,
    ) -> Result<Self, String> {
        type Books = (Drawn, (f64, f64), Pace, bool);
        type Kept = ((usize, usize), Vec<u8>, Option<Vec<u8>>, Option<Running>, Books);
        let ((street, k), body, power, spare, (drawn, went, pace, fine)): Kept = part::read(bytes, "a near car")?;
        let mut car = standing.car().ok_or("no car to read a near one over")?;
        car.read_back(&body)?;
        let kind = kind(street, k).ok_or("the save has a car this town has not")?;
        let power = power.map(|p| Power::read(kind, &p)).transpose()?;
        Ok(Self { street, k, car, power, spare, drawn, went, pace, steps: false, fine })
    }

    /// Its crank's speed, rad/s, where its engine runs.
    pub(super) fn crank(&self) -> Option<f64> {
        self.power.as_ref().map(|p| p.running(&self.car).0)
    }
}
