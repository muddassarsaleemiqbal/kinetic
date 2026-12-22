//! Cars that come and go (`lod.md` §5.1, L5): every half second some are asked for, made whole off the simulation's
//! threads and set down twelve ticks later, whatever the machine; each drives its own stretch of road, all of it at
//! 240 Hz, and is taken out of the world a while after.

use std::collections::BTreeMap;
use std::sync::Arc;

use kn_lod_core::{SimEntityId, WorkUnits};
use kn_lod_manager::{Job, PrepKind, PrepPool};
use rayon::prelude::*;

use crate::Hasher;
use crate::lod::{Car, Standing, Waves};
use crate::save::part;

/// Ticks between arrivals.
const EVERY: u64 = 120;
/// What each wheel is driven with, N·m, and what a car costs a frame: 12 work units a link or a tyre for its 18 links
/// and four tyres, as the town prices one.
const TORQUE: f64 = 60.0;
const COST: u64 = 12 * 22;

type Made = Option<Box<Car>>;

/// What makes a car.
fn make(standing: &Arc<Standing>) -> impl FnOnce() -> Made + Send + 'static {
    let standing = Arc::clone(standing);
    move || standing.car().map(Box::new)
}

/// The stream.
pub(super) struct Stream {
    standing: Arc<Standing>,
    /// How many come at a time, and the ticks each stays.
    each: usize,
    stays: u64,
    pool: PrepPool<Made>,
    /// The cars in the world, each with the tick it goes.
    cars: BTreeMap<SimEntityId, (u64, Car)>,
    next: u64,
    gone: u64,
    failed: u64,
}

/// What a save holds: the cars, the jobs under way and the next one's number, and the counts.
type Kept = (Vec<(SimEntityId, u64, Vec<u8>)>, (Vec<Job>, u64), [u64; 3]);

impl Stream {
    pub(super) fn new(standing: &Arc<Standing>, (each, stays): (usize, u64)) -> Self {
        let (standing, pool) = (Arc::clone(standing), PrepPool::new(1));
        Self { standing, each, stays, pool, cars: BTreeMap::new(), next: 0, gone: 0, failed: 0 }
    }

    /// The step from tick `now`.
    pub(super) fn step(&mut self, now: u64) {
        if now.is_multiple_of(EVERY) {
            for _ in 0..self.each {
                let _ = self.pool.ask(SimEntityId(self.next), PrepKind::Standard, now, make(&self.standing));
                self.next += 1;
            }
        }
        for (job, car) in self.pool.take_up(now) {
            match car.flatten() {
                Some(car) => {
                    self.cars.insert(job.entity, (now + self.stays, *car));
                }
                None => self.failed += 1,
            }
        }
        let before = self.cars.len();
        self.cars.retain(|_, (goes, _)| *goes > now);
        self.gone += u64::try_from(before - self.cars.len()).unwrap_or(0);
        let road = Waves::default();
        let lost: u64 = self.cars.par_iter_mut().map(|(_, (_, car))| u64::from(!car.step(&road, TORQUE))).sum();
        self.failed += lost;
    }

    /// What its cars cost a frame.
    pub(super) fn cost(&self) -> WorkUnits {
        WorkUnits(COST * u64::try_from(self.cars.len()).unwrap_or(u64::MAX))
    }

    /// Cars set down so far, and taken away.
    pub(super) fn tally(&self) -> (u64, u64) {
        (self.gone + u64::try_from(self.cars.len()).unwrap_or(0), self.gone)
    }

    /// Cars that could not be made, and steps of a car whose tyres' rows could not be set.
    pub(super) const fn failed(&self) -> u64 {
        self.failed
    }

    pub(super) fn mix(&self, h: &mut Hasher) {
        for (id, (_, car)) in &self.cars {
            h.u64(id.0);
            h.world(&car.world);
        }
    }

    pub(super) fn save(&self) -> Result<Vec<u8>, String> {
        let cars = self.cars.iter().map(|(&id, (goes, car))| Ok((id, *goes, car.save()?)));
        let cars = cars.collect::<Result<Vec<_>, String>>()?;
        part::write(&(cars, self.pool.waiting(), [self.next, self.gone, self.failed]), "the stream of cars")
    }

    pub(super) fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (cars, (jobs, next), counts): Kept = part::read(bytes, "the stream of cars")?;
        self.cars.clear();
        for (id, goes, bytes) in cars {
            let mut car = self.standing.car().ok_or("no car to read one of the stream over")?;
            car.read_back(&bytes)?;
            self.cars.insert(id, (goes, car));
        }
        let work = |job| -> (Job, Box<dyn FnOnce() -> Made + Send>) { (job, Box::new(make(&self.standing))) };
        self.pool.resume(jobs.into_iter().map(work).collect(), next);
        [self.next, self.gone, self.failed] = counts;
        Ok(())
    }
}
