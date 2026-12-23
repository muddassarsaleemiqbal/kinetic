//! The hauler's driver on his rounds between a loader and where he tips (decision §1127): he draws up beside the loader and stands on his parking
//! brake until he has his load, takes it round to the far side, tips it there standing, pulls out from under it with his body still up, and
//! comes back.
//!
//! His road is a loop whose near side runs past the loader. Each load goes on the loop's far side beside the last one, so each round is wider than
//! the one before.

use kn_math::DVec3;
use kn_physics::World;

use super::bed::Bed;
use super::build::Hauler;
use super::plant::Hands;
use crate::terrain::mud::Lane;

/// His speeds, m/s: on his way, coming up to a stop at `√(2 a s)`, and the least; and how hard he brakes for it, m/s².
const GOES: f64 = 4.0;
const CREEPS: f64 = 0.5;
const EASES: f64 = 0.6;
const PULLS: f64 = 1.2;
/// How far ahead of the truck his foot is, s: what the brakes and the engine take to answer it.
const LEADS: f64 = 0.6;
/// How near his place he stops, m, and what counts as standing, m/s.
const NEAR: f64 = 0.15;
const STILL: f64 = 0.03;
/// The body all the way up, and down, rad, and how much soil in it counts as none, kg.
const UP: f64 = 1.20;
const DOWN: f64 = 0.02;
const NONE: f64 = 50.0;
/// What he sees is heaped over its sides, kg, whatever anyone's scale says.
const HEAPS: f64 = 25_000.0;
/// How far he pulls out from under his heap before he lets the body down, m, and the longest he waits for the last of it, s.
const CLEARS: f64 = 5.0;
const PATIENCE: f64 = 8.0;

/// What he is at.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Leg {
    /// Coming up beside the loader.
    #[default]
    Comes,
    /// Standing there to be loaded.
    Loads,
    /// Taking his load to where he tips it.
    Hauls,
    /// Standing there, his body going up.
    Tips,
    /// Pulling out from under the heap.
    Clears,
    /// Parked for good: there is no more to load.
    Done,
}

/// The road: the line past the loader and where he stops on it; where he stops to tip, on the far side; and how that side moves out.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Road {
    /// The near side's `z`, and where the loop's straights start and end, m.
    pub(crate) near: f64,
    /// The straights' ends, x, m.
    pub(crate) ends: [f64; 2],
    /// Its half circles' radius on the first round, and how much wider it is each round, m.
    pub(crate) radius: (f64, f64),
    /// Where his body's middle stands to be loaded, and his front axle to tip, x, m.
    pub(crate) stops: [f64; 2],
}

impl Road {
    /// The loop on his round `n`.
    pub(crate) fn lane(&self, n: u32) -> Lane {
        let radius = self.radius.0 + f64::from(n) * self.radius.1;
        Lane { z: self.near - radius, ends: self.ends, radius }
    }

    /// How far round `lane` his front axle stands at `x`, on the near side, or on the far one, m.
    fn round_to(&self, lane: Lane, x: f64, near: bool) -> f64 {
        let [a, b] = self.ends;
        // The far side runs along `x` from the loop's start, and the near one back against it.
        if near { (b - a) + core::f64::consts::PI * lane.radius + (b - x) } else { x - a }
    }

    /// How far round `lane` his front axle stands when his body's middle, behind it as he goes against `x`, is where it is loaded.
    pub(crate) fn loads(&self, lane: Lane) -> f64 {
        self.round_to(lane, self.stops[0] - Hauler::axle() + Bed::along(), true)
    }
}

/// The driver.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Rounds {
    /// What he is at, and for how long, s.
    pub(crate) leg: Leg,
    since: f64,
    /// The loads he has tipped.
    pub(crate) tipped: u32,
    road: Road,
    /// The load he goes with, kg, less half of what the loader's next bucket would add.
    enough: f64,
    /// What he has by the loader's scale, kg: its bucketfuls since he came back empty.
    told: f64,
}

impl Rounds {
    /// On his way to the loader round `road` with `has` in it already, to go once he has `enough`, kg.
    pub(crate) fn new(road: Road, (has, enough): (f64, f64)) -> Self {
        Self { leg: Leg::Comes, since: 0.0, tipped: 0, road, enough, told: has }
    }

    /// The loader's driver has tipped another `bucketful` into it, kg by his scale.
    pub(crate) fn told(&mut self, bucketful: f64) {
        self.told += bucketful;
    }

    /// Where the body's middle is once he stands to be loaded, m, for the loader's driver.
    pub(crate) fn waits(&self, world: &World, truck: &Hauler) -> Option<DVec3> {
        let bed = truck.bed.as_ref().filter(|_| self.leg == Leg::Loads)?;
        world.pose(bed.body).map(|p| p.position)
    }

    /// What he does over the coming step of `h`; `clear` where the loader's bucket is not over him and `more` where there is more to come from it.
    pub(crate) fn drive(&mut self, world: &World, truck: &mut Hauler, (clear, more): (bool, bool), h: f64) {
        self.since += h;
        let Some((up, _)) = truck.bed.as_ref().map(|bed| bed.up(world)) else { return };
        let going = world.velocity(truck.front).map_or(0.0, |(v, _)| v.length());
        let load = truck.bed.as_ref().map_or(0.0, |bed| bed.load.soil().mass().value());
        let left = match self.leg {
            Leg::Comes | Leg::Loads => self.road.loads(truck.lane) - truck.s,
            Leg::Hauls | Leg::Tips => self.road.round_to(truck.lane, self.road.stops[1], false) - truck.s,
            Leg::Clears | Leg::Done => f64::INFINITY,
        };
        // Round the loop's own start, which he passes on his way to tip.
        let left = if left < -5.0 { left + truck.lane.length() } else { left };
        let there = left < NEAR && going < STILL;
        let next = match self.leg {
            Leg::Comes if there => Some(Leg::Loads),
            Leg::Loads if clear && (self.told > self.enough || load > HEAPS || !more && load > NONE) => {
                Some(Leg::Hauls)
            }
            Leg::Loads if clear && !more => Some(Leg::Done),
            Leg::Hauls if there => Some(Leg::Tips),
            Leg::Tips if up > UP && (load < NONE || self.since > PATIENCE + 10.0) => Some(Leg::Clears),
            Leg::Clears if self.since > CLEARS / PULLS && up < DOWN => {
                self.tipped += 1;
                self.told = 0.0;
                Some(Leg::Comes)
            }
            _ => None,
        };
        if let Some(next) = next {
            (self.leg, self.since) = (next, 0.0);
            if next == Leg::Hauls {
                // From the near side, which is every round's own, onto this round's loop.
                let wider = self.road.lane(self.tipped);
                truck.s = truck.s.rem_euclid(truck.lane.length())
                    + core::f64::consts::PI * (wider.radius - truck.lane.radius);
                truck.lane = wider;
            }
        }
        let left = left - LEADS * going;
        let up_to = |left: f64| {
            if left < NEAR { 0.0 } else { libm::sqrt(2.0 * EASES * (left - NEAR)).clamp(CREEPS, GOES) }
        };
        let stands = Hands { parks: true, ..Hands::default() };
        let hands = match self.leg {
            Leg::Comes | Leg::Hauls => Hands { speed: up_to(left), retards: true, ..Hands::default() },
            Leg::Loads | Leg::Done => stands,
            Leg::Tips => Hands { tips: 1.0, ..stands },
            Leg::Clears => {
                let clear = self.since > CLEARS / PULLS;
                Hands { speed: PULLS, tips: if clear { -1.0 } else { 0.0 }, ..Hands::default() }
            }
        };
        if let Some(plant) = truck.plant() {
            plant.take(hands);
        }
    }
}
