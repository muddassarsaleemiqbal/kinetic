//! A statistical vehicle brought near (`lod-systems.md` §3.2): simulated as a whole vehicle by the caller, while its
//! driver, engine map and books here go on, and its lane keeps its place, so that the vehicle behind it still follows
//! it and nothing it carries is lost or counted twice.

use kn_units::{Kelvin, Kilograms, Meters, MetersPerSecond, NewtonMeters, Newtons};

use super::ring::count;
use super::step::{asks, booked, moved};
use super::{StatAgent, StatWorld};

/// What a near vehicle's own body is given over a step.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Drawn {
    /// The torque on its driven wheels, all of them, ahead: its engine's through its gears, or its brakes' (negative).
    pub torque: NewtonMeters,
    /// Its drive's push along its way, whatever gives it; its brakes' hold where negative.
    pub push: Newtons,
    /// The drag of its shape, and of its lift or hull, against its way.
    pub drag: Newtons,
    /// The torque its driver asks of its engine at the crank, its alternator's share in it, and the overall ratio of the
    /// gear that takes it to the wheels: for a vehicle whose own engine runs in place of its map
    /// ([`StatWorld::keep`]).
    pub engine: NewtonMeters,
    /// See `engine`.
    pub ratio: f64,
    /// The alternator's share of `engine`.
    pub alternator: NewtonMeters,
}

/// The speed below which a vehicle whose driver wants to stand is held by its brakes, m/s: slower than an automatic creeps.
const CRAWL: f64 = 0.02;

impl StatWorld {
    /// Brings vehicle `k` near at master tick `now`: moved on to that tick and returned, to be set down as a whole
    /// vehicle where it is, and left out of the statistical steps until [`StatWorld::send_far`]. `None` if there is no
    /// such vehicle or it is near already.
    pub fn bring_near(&mut self, k: usize, now: u64) -> Option<StatAgent> {
        if self.is_near(k) {
            return None;
        }
        let last = self.agents().get(k)?.last;
        let mut a = *self.agents().get(k)?;
        if now > last {
            a = StatAgent { last: now, ..self.stepped(k, seconds(now - last))? };
        }
        self.set(k, a, true);
        Some(a)
    }

    /// What near vehicle `k`'s driver asks of its engine or brakes over the step to master tick `now`, and its books for
    /// that step kept. `None` if it is not near.
    pub fn drive(&mut self, k: usize, now: u64) -> Option<Drawn> {
        if !self.is_near(k) {
            return None;
        }
        let a = *self.agents().get(k)?;
        if now <= a.last {
            return Some(Drawn::default());
        }
        let h = seconds(now - a.last);
        let (kind, around) = (self.kind(&a)?, self.around(k)?);
        let asked = asks(&a, kind, around, self.ahead(k), h);
        // Standing with no wish to go on, its driver keeps the brakes pressed, on a hill too; and one who wants to stand
        // presses them once all but still, and does not follow a wish of a millimetre a second.
        let halts = a.speed.value() <= CRAWL && kind.driver.desired.value() <= CRAWL;
        let torque = if halts || a.speed.value() == 0.0 && asked.force <= 0.0 {
            -kind.weighs(&a) * kind.braking.value() * kind.radius.value()
        } else {
            asked.at_wheels(kind)
        };
        let drawn = Drawn {
            torque: NewtonMeters::new(torque),
            push: Newtons::new(asked.force),
            drag: Newtons::new(asked.drag),
            engine: NewtonMeters::new(asked.at_crank()),
            ratio: asked.ratio(),
            alternator: NewtonMeters::new(asked.shaft),
        };
        let b = StatAgent { last: now, ..booked(&a, kind, around, &asked, h) };
        self.set(k, b, true);
        Some(drawn)
    }

    /// Tells near vehicle `k` how far its body went along its route since it was last told, and how fast it goes now.
    /// Says nothing for one that is not near.
    pub fn follow(&mut self, k: usize, run: Meters, speed: MetersPerSecond) {
        let Some(a) = self.agents().get(k).copied().filter(|_| self.is_near(k)) else { return };
        let (Some(kind), Some(around)) = (self.kind(&a), self.around(k)) else { return };
        let (radius, ring) = (kind.radius.value(), around.ring);
        let b = moved(&a, ring, radius, (run.value(), speed.value()));
        self.set(k, b, true);
    }

    /// Tells near vehicle `k` what its own engine has left it, in place of what its map did: the fuel it carries and its
    /// coolant's temperature. Says nothing for one that is not near.
    pub fn keep(&mut self, k: usize, fuel: Kilograms, engine: Kelvin) {
        if let Some(a) = self.agents().get(k).copied().filter(|_| self.is_near(k)) {
            self.set(k, StatAgent { fuel, engine, ..a }, true);
        }
    }

    /// Sends vehicle `k` far again: from its next step it is a statistical vehicle, from where its body was.
    pub fn send_far(&mut self, k: usize) {
        if let Some(a) = self.agents().get(k).copied() {
            self.set(k, a, false);
        }
    }

    /// Every vehicle's state and whether it is near, in the order they were added: what a save keeps.
    #[must_use]
    pub fn kept(&self) -> Vec<(StatAgent, bool)> {
        self.agents().iter().enumerate().map(|(k, a)| (*a, self.is_near(k))).collect()
    }

    /// Takes back what [`StatWorld::kept`] gave, in a world of the same vehicles. Whether it had them all and no other;
    /// the world is left as it was where not.
    pub fn restore(&mut self, kept: &[(StatAgent, bool)]) -> bool {
        let same =
            |(a, (b, _)): (&StatAgent, &(StatAgent, bool))| (a.id, a.lane, a.archetype) == (b.id, b.lane, b.archetype);
        if kept.len() != self.agents().len() || !self.agents().iter().zip(kept).all(same) {
            return false;
        }
        for (k, &(a, near)) in kept.iter().enumerate() {
            self.set(k, a, near);
        }
        true
    }

    /// The least room between two vehicles of a lane, bumper to bumper; [`f64::INFINITY`] with no two in any.
    #[must_use]
    pub fn least_room(&self) -> Meters {
        let gaps = (0..self.agents().len()).filter_map(|k| self.ahead(k));
        Meters::new(gaps.map(|(gap, _)| gap).fold(f64::INFINITY, f64::min))
    }
}

/// `ticks` of the master clock, s.
fn seconds(ticks: u64) -> f64 {
    count(usize::try_from(ticks).unwrap_or(usize::MAX)) / super::world::RATE
}
