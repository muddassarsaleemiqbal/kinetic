//! Two of a kind on the same road, one whole all the while and one simplified as the player flies 3 km off and made
//! whole again as they come back, and what is different between them (`lod.md` §7.2, the lab's bench 1; plan 1.41).
//!
//! Each is the same car of the same empty town ([`LivingTown`] with one car on a street), driven by the same driver.
//! The first town's player rides with its car, so that it is never less than LOD0; the second's leaves it square to
//! its street, away from every other, and comes back.

use kn_lod_core::SIM_BUDGET_WU;
use kn_math::DVec3;
use kn_physics::{BodyId, Pose, Shape};

use super::living::{EYE, LivingSize, LivingTown, Player};
use crate::Hasher;
use crate::save::{Whole, part};

/// The street the two are on, which runs east along the town's south side, and their number there.
const STREET: usize = 0;
const CAR: usize = 0;
/// How far the player flies, m, how fast, m/s, and how long they stay by the car before they leave, s.
const FAR: f64 = 3_000.0;
const FLIES: f64 = 120.0;
const STAYS: f64 = 5.0;

/// What one of the two is and holds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CarState {
    /// Its tier, 0 to 3.
    pub tier: usize,
    /// How far it has run, m, and its speed, m/s.
    pub run: f64,
    /// See `run`.
    pub speed: f64,
    /// Its energy of motion with its wheels', J.
    pub energy: f64,
    /// Its fuel, kg, its battery's charge, C, and its engine's coolant, K.
    pub fuel: f64,
    /// See `fuel`.
    pub charge: f64,
    /// See `fuel`.
    pub coolant: f64,
    /// How far its frame rides over where it would stand, m. `None` for a statistical one, which has no springs.
    pub ride: Option<f64>,
}

/// A body of one of the two, for the lab: which, its shape, and where it is from the point of the road under its
/// frame, m.
pub type Tail = (BodyId, Shape, Pose);

/// The two.
pub struct FarAndBack {
    whole: LivingTown,
    cycled: LivingTown,
    /// How far off the second's player is, m; who sets it, a pilot or the flight there and back; and frames gone.
    off: f64,
    piloted: bool,
    frames: u64,
    /// Seconds the last frame spent choosing and changing the second's tiers.
    lod: f64,
}

impl FarAndBack {
    /// The two at the start of the flight. `None` if they cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let town = || LivingTown::sized(LivingSize { streets: 1, each: 1, beyond: 0 }, 1);
        Some(Self { whole: town()?, cycled: town()?, off: 0.0, piloted: false, frames: 0, lod: 0.0 })
    }

    /// Has a pilot take the player `off` metres from the car, or the flight go on by itself where there is none.
    pub const fn fly(&mut self, off: Option<f64>) {
        self.piloted = off.is_some();
        if let Some(off) = off {
            self.off = off;
        }
    }

    /// How far off the flight has the player `t` seconds into it, m: beside the car, out, and back, over and over.
    fn flight(t: f64) -> f64 {
        let leg = FAR / FLIES;
        let into = t.rem_euclid(STAYS + 2.0 * leg) - STAYS;
        (FLIES * into.min(2.0 * leg - into)).max(0.0)
    }

    /// How far off the player is, m, and how many times they have been out and back by themselves.
    #[must_use]
    pub fn player(&self) -> (f64, u64) {
        let round = 60 * 55;
        (self.off, self.frames / round)
    }

    /// Leads each town's player to its own car, and the second's off from it.
    fn lead(&mut self) {
        let was = self.off;
        if !self.piloted {
            self.off = Self::flight(crate::time_of(self.frames, 1.0 / 60.0));
        }
        let leaves = 60.0 * (self.off - was);
        for (town, off, leaves) in [(&mut self.whole, 0.0, 0.0), (&mut self.cycled, self.off, leaves)] {
            let Some((_, a, [x, y, _], _)) = town.car(STREET, CAR) else { continue };
            let speed = a.speed.value();
            let player = Player { place: (x, y - off), way: (0.0, 1.0), velocity: (speed, -leaves), eye: EYE };
            town.lead(player, SIM_BUDGET_WU);
        }
    }

    /// What the two are and hold: the whole one, and the one that comes and goes.
    #[must_use]
    pub fn cars(&self) -> Option<[CarState; 2]> {
        let state = |town: &LivingTown| {
            let (tier, a, _, _) = town.car(STREET, CAR)?;
            let kind = town.kind(STREET, CAR)?;
            let (r, v) = (kind.radius.value(), a.speed.value());
            Some(CarState {
                tier: tier.index(),
                run: a.odometer.value(),
                speed: v,
                energy: 0.5 * (kind.mass.value() + kind.wheels.value() / (r * r)) * v * v,
                fuel: a.fuel.value(),
                charge: a.charge.value(),
                coolant: a.engine.value(),
                ride: town.lift(STREET, CAR),
            })
        };
        Some([state(&self.whole)?, state(&self.cycled)?])
    }

    /// The two's bodies as they stand, none for a statistical one, and how far along their road each is, m.
    #[must_use]
    pub fn drawn(&self) -> [(Vec<Tail>, f64); 2] {
        [&self.whole, &self.cycled].map(|town| {
            let Some((_, a, _, car)) = town.car(STREET, CAR) else { return (Vec::new(), 0.0) };
            let bodies = car.map(|car| {
                let at = car.motion().0.position.x;
                let body = |b: BodyId| {
                    let pose = car.world.pose(b)?;
                    Some((b, car.world.shape(b)?, Pose::new(pose.position - DVec3::X * at, pose.rotation)))
                };
                car.world.bodies().filter_map(body).collect()
            });
            (bodies.unwrap_or_default(), a.odometer.value())
        })
    }

    /// Changes of the second's tier so far, finer and coarser, and the cars of either whose rows or changes failed.
    #[must_use]
    pub fn changes(&self) -> ([u32; 2], usize) {
        let r = self.cycled.reading();
        ([r.finer.iter().sum(), r.coarser.iter().sum()], self.whole.faults() + self.cycled.faults())
    }

    /// Seconds the last frame spent choosing and changing the second's tiers.
    #[must_use]
    pub const fn lod(&self) -> f64 {
        self.lod
    }
}

impl Whole for FarAndBack {
    fn frame(&mut self) {
        self.lead();
        self.lod = 0.0;
        for _ in 0..4 {
            self.whole.step();
            self.cycled.step();
            self.lod += self.cycled.reading().lod;
        }
        self.frames += 1;
    }

    fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        h.u64(self.whole.hash());
        h.u64(self.cycled.hash());
        h.finish()
    }

    fn save(&self) -> Result<Vec<u8>, String> {
        let towns = [self.whole.save()?, self.cycled.save()?];
        part::write(&(towns, self.off, self.piloted, self.frames), "the two cars")
    }

    fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (towns, off, piloted, frames): ([Vec<u8>; 2], _, _, _) = part::read(bytes, "the two cars")?;
        self.whole.load(&towns[0])?;
        self.cycled.load(&towns[1])?;
        (self.off, self.piloted, self.frames) = (off, piloted, frames);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The player flies 3 km off and back in 50 s: the car is LOD0, 1, 2, 3 and back, and beside it again it is where its
    /// twin is to 0.25 % of what it has run, at its speed to 0.05 m/s, has burnt what it has to LOD-13's 1.5 %, and has its
    /// charge and its ride.
    #[test]
    fn a_car_left_and_come_back_to_is_as_its_twin_that_was_never_left() {
        let mut two = FarAndBack::new().unwrap();
        let [start, _] = two.cars().unwrap();
        let mut seen = [false; 4];
        // The tiers follow the player's distance a few frames late, so the first second is not looked at.
        for frame in 0..60 * 56 {
            two.frame();
            let [whole, cycled] = two.cars().unwrap();
            seen[cycled.tier] = true;
            assert!(frame < 60 || whole.tier == 0, "frame {frame}: {whole:?}");
        }
        assert_eq!((seen, two.changes().1), ([true; 4], 0));
        let [whole, cycled] = two.cars().unwrap();
        assert!(cycled.tier == 0, "{cycled:?}");
        let burnt = start.fuel - whole.fuel;
        println!("{whole:?}\n{cycled:?}\nburnt {burnt}");
        assert!((cycled.run / whole.run - 1.0).abs() < 2.5e-3, "{cycled:?} against {whole:?}");
        assert!((cycled.speed - whole.speed).abs() < 0.05, "{cycled:?} against {whole:?}");
        assert!((cycled.fuel - whole.fuel).abs() < 0.015 * burnt, "{cycled:?} against {whole:?}, burnt {burnt}");
        assert!((cycled.charge - whole.charge).abs() < 1e-3 * whole.charge, "{cycled:?} against {whole:?}");
        assert!((cycled.ride.unwrap() - whole.ride.unwrap()).abs() < 1e-3, "{cycled:?} against {whole:?}");
    }
}
