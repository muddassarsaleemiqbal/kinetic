//! A statistical vehicle brought near (`lod-systems.md` §3.2): simulated as a whole vehicle by the caller, while its
//! driver, engine map and books here go on, and its lane keeps its place, so that the vehicle behind it still follows
//! it and nothing it carries is lost or counted twice.

use kn_units::{Kelvin, Kilograms, Meters, MetersPerSecond, NewtonMeters, Newtons};

use super::ring::count;
use super::step::{asks, booked, moved};
use super::{StatAgent, StatWorld};

/// What a near vehicle's own body is given over a step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Drawn {
    /// The torque on its driven wheels, all of them, ahead: its engine's through its gears, or its brakes' (negative).
    pub torque: NewtonMeters,
    /// Its air drag, against its way.
    pub drag: Newtons,
    /// The torque its driver asks of its engine at the crank, its alternator's share in it, and the overall ratio of the
    /// gear that takes it to the wheels: for a vehicle whose own engine runs in place of its map
    /// ([`StatWorld::keep`]).
    pub engine: NewtonMeters,
    /// See `engine`.
    pub ratio: f64,
}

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
        let (kind, around) = (self.kind(&a)?, self.around());
        let asked = asks(&a, kind, around, self.ahead(k), h);
        let drawn = Drawn {
            torque: NewtonMeters::new(asked.at_wheels(kind)),
            drag: Newtons::new(asked.drag),
            engine: NewtonMeters::new(asked.at_crank(kind)),
            ratio: asked.ratio,
        };
        let b = StatAgent { last: now, ..booked(&a, kind, around.ambient, &asked, h) };
        self.set(k, b, true);
        Some(drawn)
    }

    /// Tells near vehicle `k` how far its body went along its route since it was last told, and how fast it goes now.
    /// Says nothing for one that is not near.
    pub fn follow(&mut self, k: usize, run: Meters, speed: MetersPerSecond) {
        let Some(a) = self.agents().get(k).copied().filter(|_| self.is_near(k)) else { return };
        let Some(radius) = self.kind(&a).map(|kind| kind.radius.value()) else { return };
        let b = moved(&a, self.ring(), radius, (run.value(), speed.value()));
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
}

/// `ticks` of the master clock, s.
fn seconds(ticks: u64) -> f64 {
    count(usize::try_from(ticks).unwrap_or(usize::MAX)) / super::world::RATE
}
