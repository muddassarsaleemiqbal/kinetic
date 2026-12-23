//! A carried load: an exact ledger of soil, and the payload it puts on its body.
//!
//! The soil sits on the body's floor as a level block of its loose volume: `V = Σ mₖ / ρ_loose,k` over the kinds
//! (loose density, §3.5), as deep as `V` over the floor's area. Its centre is half that depth above the floor's centre,
//! and its inertia about that centre is the solid cuboid's, `m (b² + c²) / 12` about each axis for the two sides across
//! it (Meriam & Kraige, *Engineering Mechanics: Dynamics*, 7th ed., 2012, Appendix D). The payload goes on the body
//! through `World::set_body_payload` (§6.3), never `set_mass`, so the packed solver is left alone. Soil that comes in
//! from the bank comes at rest, so the body pays the momentum to bring it to its own speed; soil poured out leaves at
//! the body's own velocity at the load's centre, so pouring gives no kick. Stones in it (`crate::boulders`) add their own weight and bulk.

use kn_math::{DMat3, DVec3};
use kn_physics::{BodyId, Payload, World};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_units::{Kilograms, Meters};

use crate::boulders::{ROCK, Slab};

/// A stone in a load (`crate::boulders`).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Aboard {
    /// Half its sides, m.
    pub(crate) half: DVec3,
    /// The bottom of the pit it lay in, m, and what blows have put into it, J, as it had them on the ground.
    pub(crate) floor: f64,
    pub(crate) struck: f64,
    /// What it is where it is a piece of paving.
    #[serde(default)]
    pub(crate) slab: Option<Slab>,
    /// The loose volume of the soil under it, m³.
    pub(crate) over: f64,
}

impl Aboard {
    /// Its volume, m³.
    pub(crate) fn volume(&self) -> f64 {
        8.0 * self.half.x * self.half.y * self.half.z
    }

    /// Its mass, kg.
    fn mass(&self) -> f64 {
        self.volume() * if self.slab.is_some() { Slab::material().density.value() } else { ROCK.value() }
    }
}

/// The soil a body carries on a floor of its own.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Load {
    body: BodyId,
    floor: DVec3,
    width: f64,
    length: f64,
    soil: Ledger,
    /// The stones in it, and those that have gone over its edge and are not yet bodies.
    #[serde(default)]
    stones: Vec<Aboard>,
    #[serde(default)]
    over: Vec<Aboard>,
}

impl Load {
    /// An empty load on `body`'s floor: its centre at `floor` in the body's frame (metres from its centre of mass
    /// along its axes), the body's `+y` up through it, `width` along the body's `x` and `length` along its `z`.
    /// `None` for a floor that is not finite or has no area.
    #[must_use]
    pub fn new(body: BodyId, floor: DVec3, width: Meters, length: Meters) -> Option<Self> {
        let (width, length) = (width.value(), length.value());
        let real = floor.is_finite() && width.is_finite() && length.is_finite() && width > 0.0 && length > 0.0;
        real.then_some(Self { body, floor, width, length, soil: Ledger::new(), stones: Vec::new(), over: Vec::new() })
    }

    /// The soil carried, by kind.
    #[must_use]
    pub const fn soil(&self) -> &Ledger {
        &self.soil
    }

    /// The body it rides on.
    #[must_use]
    pub const fn body(&self) -> BodyId {
        self.body
    }

    /// Takes in all of `soil` from the bank, where it was at rest, and puts the new load on the body. False, and
    /// nothing moved, where a count would overflow or the body takes no payload.
    pub fn fill(&mut self, world: &mut World, soil: &mut Ledger) -> bool {
        let mut next = self.soil;
        let mut from = *soil;
        if !next.absorb(&mut from)
            || !world.set_body_payload(self.body, self.payload_of(&next, &self.stones), DVec3::ZERO)
        {
            return false;
        }
        self.soil = next;
        *soil = from;
        true
    }

    /// Pours `ticks` (at most all it holds) out, shared among the kinds as `Ledger::take` shares them, leaving at the
    /// body's own velocity at the load's centre, and returns them. Nothing pours where the body takes no payload.
    pub fn pour(&mut self, world: &mut World, ticks: u64) -> Ledger {
        let mut next = self.soil;
        let out = next.take(ticks);
        // A stone goes with the soil it lies on.
        let left = volume(&next) * (1.0 + 1e-9);
        let (stay, go): (Vec<Aboard>, Vec<Aboard>) = self.stones.iter().partition(|s| s.over < left);
        let after = self.payload_of(&next, &stay);
        // Where the body's own point leaves: the remaining load's centre, or the whole load's when it all goes
        // (`set_body_payload` measures the exchange there).
        let at = if after.mass.value() > 0.0 { after.centre } else { self.payload().centre };
        let Some(entry) = velocity_at(world, self.body, at) else { return Ledger::new() };
        if !world.set_body_payload(self.body, after, entry) {
            return Ledger::new();
        }
        self.soil = next;
        self.stones = stay;
        self.over.extend(go);
        out
    }

    /// Takes in `stone`, moving at `velocity`, on the soil it has. False, and nothing moved, where the body takes no payload.
    pub(crate) fn board(&mut self, world: &mut World, stone: Aboard, velocity: DVec3) -> bool {
        let mut stones = self.stones.clone();
        stones.push(Aboard { over: volume(&self.soil), ..stone });
        if !world.set_body_payload(self.body, self.payload_of(&self.soil, &stones), velocity) {
            return false;
        }
        self.stones = stones;
        true
    }

    /// The stones it carries: how many, and their mass.
    #[must_use]
    pub fn stones(&self) -> (usize, Kilograms) {
        (self.stones.len(), Kilograms::new(self.stones.iter().map(Aboard::mass).sum()))
    }

    /// The next stone that has gone over its edge, still to be made a body.
    pub(crate) fn next_over(&self) -> Option<&Aboard> {
        self.over.first()
    }

    /// Forgets that stone: it is one now.
    pub(crate) fn went_over(&mut self) {
        if !self.over.is_empty() {
            self.over.remove(0);
        }
    }

    /// The payload the load puts on its body.
    #[must_use]
    pub fn payload(&self) -> Payload {
        self.payload_of(&self.soil, &self.stones)
    }

    /// Its loose volume, m³, its stones' among it.
    #[must_use]
    pub fn volume(&self) -> f64 {
        volume(&self.soil) + rock(&self.stones)
    }

    /// The floor's sides, along the body's `x` and its `z`, m.
    pub(crate) const fn floor(&self) -> [f64; 2] {
        [self.width, self.length]
    }

    /// The floor's area, m².
    pub(crate) const fn floor_area(&self) -> f64 {
        self.width * self.length
    }

    fn payload_of(&self, soil: &Ledger, stones: &[Aboard]) -> Payload {
        let mass = soil.mass().value() + stones.iter().map(Aboard::mass).sum::<f64>();
        if mass <= 0.0 {
            return Payload::NONE;
        }
        let (b, c) = (self.width, self.length);
        let h = (volume(soil) + rock(stones)) / (b * c);
        let k = mass / 12.0;
        let inertia = DMat3::from_diagonal(DVec3::new(k * (h * h + c * c), k * (b * b + c * c), k * (b * b + h * h)));
        Payload { mass: Kilograms::new(mass), centre: self.floor + DVec3::Y * (0.5 * h), inertia }
    }
}

/// The volume of `stones`, m³.
fn rock(stones: &[Aboard]) -> f64 {
    stones.iter().map(Aboard::volume).sum()
}

/// The loose volume of `soil`, m³: each kind's mass over its loose density.
pub(super) fn volume(soil: &Ledger) -> f64 {
    SoilKind::ALL.iter().fold(0.0, |sum, &k| {
        let mut one = Ledger::new();
        let mass = if one.add(k, soil.ticks(k)) { one.mass().value() } else { 0.0 };
        sum + mass / k.params().loose_density.value()
    })
}

/// The world velocity of the point `at` (in `body`'s frame) of `body`.
fn velocity_at(world: &World, body: BodyId, at: DVec3) -> Option<DVec3> {
    let pose = world.pose(body)?;
    let (v, w) = world.velocity(body)?;
    Some(v + w.cross(pose.rotation * at))
}
