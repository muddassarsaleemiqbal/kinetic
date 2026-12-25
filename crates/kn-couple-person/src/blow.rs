//! What strikes the body, and what puts it out (`person-body-balance.md` §4.3).
//!
//! A segment's normal speed as it first meets a thing is read from the step before, when nothing had stopped it yet, against the
//! thing's own, and the pair's stiffness gives the blow's severity ([`SurfacePair`]), so it does not hang on the solver's step. A thing
//! lighter than the segment gives before it does ([`Severity::between`]). A head blow past a HIC of 1,000 puts the person
//! out, and so does a lightning stroke's current through the heart; one through the legs drops them ([`Person::shocked`]). Out, the
//! body goes limp where it is and falls unbraced, and nothing in it gets up until it comes round
//! ([`kn_person_balance::fall::Fall::fell`]).

use kn_math::DVec3;
use kn_person_balance::fall::GOOD;
use kn_person_body::impact::REPORTED_IMPULSE;
use kn_person_body::{ImpactEvent, Segment, SurfacePair};
use kn_physics::{BodyId, Touch, World};
use kn_units::{MetersPerSecond, Newtons, Pascals};
use kn_weather_lightning::{Harm, Shock};

use crate::rig::Person;

/// How long legs that a stroke's current ran through will not carry, ms: a stun gun's cycle, which they answer to the same way
/// (estimate).
const LEGS: u64 = 5_000;
/// Young's moduli that part hard things (steel, concrete, wood) from firm soil and rubber, and those from turf.
const HARD: Pascals = Pascals::new(1e9);
const FIRM: Pascals = Pascals::new(1e7);
/// The slowest blow looked at, m/s: a tenth of a head's HIC-1000 speed on concrete.
const SOFTEST: f64 = 0.3;

/// How long a push lasts on the torso before it pins a person, s: a blow does not (estimate).
const STAYS: f64 = 0.3;
/// The most a person lying under a load can push it off with, N: what men bore against a bar at their chests, 623 to 800 N
/// (Hopkins and others 1993, as Fruin quotes it).
const LIFTS: f64 = 800.0;

/// What the body keeps from step to step to read a blow by: each segment's velocity, linear and about its middle, and what it
/// touched.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Before {
    moved: Vec<(DVec3, DVec3)>,
    /// The things each segment touched, by its place among the segments; none known before the first look.
    #[serde(default)]
    touching: Option<Vec<(usize, BodyId)>>,
    /// The hardest push on the torso last step, N: the load lying on a pinned chest.
    pressed: f64,
    /// The same as it has stayed on them, N: over [`STAYS`].
    pinned: f64,
    /// The world's step it was last read after.
    #[serde(default)]
    read: Option<u64>,
    /// The blows of the last step.
    #[serde(skip)]
    blows: Vec<ImpactEvent>,
}

/// The hardest push any one thing lays on a body, N: a thing resting on it touches at several points, and its load
/// is what they carry together.
fn pressed(touches: &[Touch]) -> f64 {
    let mut each: Vec<(BodyId, f64)> = Vec::new();
    for t in touches {
        let push = t.force.dot(t.normal).abs();
        if let Some(found) = each.iter_mut().find(|(b, _)| *b == t.other) {
            found.1 += push;
        } else {
            each.push((t.other, push));
        }
    }
    each.iter().map(|(_, push)| *push).fold(0.0, f64::max)
}

/// What `touches` press a body between two sides with, N: what is left of the pushes once they have cancelled.
fn squeeze(touches: &[Touch]) -> f64 {
    let push: DVec3 = touches.iter().map(|t| t.force).sum();
    0.5 * (touches.iter().map(|t| t.force.length()).sum::<f64>() - push.length())
}

/// The surface `other` meets a body with.
fn surface(world: &World, other: BodyId) -> SurfacePair {
    let modulus = world.material(other).map_or(HARD, |m| m.youngs_modulus);
    if modulus >= HARD {
        SurfacePair::SteelOrConcrete
    } else if modulus >= FIRM {
        SurfacePair::CompactedSoil
    } else {
        SurfacePair::Turf
    }
}

impl Person {
    /// The blows the body took in the last step the balance looked at: those over 150 N·s, and every severe one.
    #[must_use]
    pub fn blows(&self) -> &[ImpactEvent] {
        &self.before.blows
    }

    /// What is pressing on the chest now, N: the hardest push any one thing lays on the torso, which is the load a
    /// person pinned under something cannot breathe against (`kn_person_physio::crush`). Lying on the ground it is
    /// their own weight through their back, which is borne; under a slab it is the slab's.
    #[must_use]
    pub fn pressed(&self) -> Newtons {
        Newtons::new(self.before.pressed)
    }

    /// The load that has stayed on the chest, N: [`Self::pressed`] without its blows.
    #[must_use]
    pub const fn pinned_by(&self) -> Newtons {
        Newtons::new(self.before.pinned)
    }

    /// Whether more lies on them than they can push off.
    pub(crate) fn held_down(&self) -> bool {
        self.before.pinned > LIFTS
    }

    /// A lightning stroke's `shock` goes through the person: their legs give way, or it stops their heart and they are out until
    /// they are brought round ([`Self::come_round`]).
    pub fn shocked(&mut self, shock: &Shock) {
        match shock.harm() {
            Harm::Felt => {}
            Harm::Falls => self.fall.fell(LEGS),
            Harm::Heart => self.fall.fell(GOOD),
        }
    }

    /// Puts the person out for `ms` milliseconds, or [`GOOD`].
    pub fn put_out(&mut self, ms: u64) {
        self.fall.fell(ms);
    }

    /// Whether the person is out, limp.
    #[must_use]
    pub const fn is_out(&self) -> bool {
        self.fall.is_out()
    }

    /// Brings the person round: they get up from where they lie.
    pub fn come_round(&mut self) {
        self.breathes_again();
        self.fall.fell(0);
    }

    /// Reads the last step's blows from the bodies, once, and puts the person out by a severe one to the head.
    pub(crate) fn read_blows(&mut self, world: &World) {
        // One who runs or climbs and falls out of it goes through two postures in that step.
        if self.before.read.replace(world.steps()) == Some(world.steps()) {
            return;
        }
        let mut before = core::mem::take(&mut self.before);
        before.blows.clear();
        let mut touches = Vec::new();
        let had = before.touching.take();
        let mut have: Vec<(usize, BodyId)> = Vec::new();
        for (i, (&b, segment)) in self.bodies.iter().zip(Segment::ALL).enumerate() {
            world.touches(b, &mut touches);
            touches.retain(|t| !self.bodies.contains(&t.other));
            if segment == Segment::Torso {
                before.pressed = pressed(&touches);
                let dt = world.settings().step.value();
                before.pinned += (before.pressed - before.pinned) * dt / (STAYS + dt);
            }
            for t in &touches {
                if !have.contains(&(i, t.other)) {
                    have.push((i, t.other));
                }
            }
            // A head on the ground is struck by what comes down on it all the same: what it lay on already gives no blow.
            if let (Some(had), Some(&moved)) = (&had, before.moved.get(i)) {
                let new: Vec<Touch> = touches.iter().filter(|t| !had.contains(&(i, t.other))).copied().collect();
                before.blows.extend(self.blow(world, (b, segment), moved, (&touches, &new)));
            }
        }
        before.touching = Some(have);
        before.moved = self.bodies.iter().map(|b| world.velocity(*b).unwrap_or_default()).collect();
        if before.blows.iter().any(|b| b.segment == Segment::HeadNeck && b.severe()) {
            self.fall.fell(GOOD);
        }
        self.before = before;
    }

    /// Whether segment `i` may have touched anything but the body itself this step: not where the look for blows, which goes over all of
    /// them once a step, found nothing.
    pub(crate) fn may_touch(&self, world: &World, i: usize) -> bool {
        let seen = self.before.touching.as_ref().filter(|_| self.before.read == Some(world.steps()));
        seen.is_none_or(|seen| seen.iter().any(|(s, _)| *s == i))
    }

    /// The blow `segment`'s body took from the `new` ones of its `touches`, having moved so before; none where it is not worth
    /// telling.
    fn blow(
        &self,
        world: &World,
        (body, segment): (BodyId, Segment),
        (v, w): (DVec3, DVec3),
        (touches, new): (&[Touch], &[Touch]),
    ) -> Option<ImpactEvent> {
        let dt = world.settings().step;
        let middle = world.pose(body)?.position;
        let mass = self.layout.segments.get(segment.index())?.mass;
        let met = |t: &Touch| {
            let here = v + w.cross(t.at - middle);
            // What it gave at every point it met the body at: a block that comes down flat is stopped at several.
            let gave: DVec3 = touches.iter().filter(|o| o.other == t.other).map(|o| o.force).sum();
            let push = gave.dot(t.normal).max(0.0);
            let their = world
                .pose(t.other)
                .zip(world.velocity(t.other))
                .map_or(DVec3::ZERO, |(p, (v, w))| v + w.cross(t.at - p.position));
            // It had not yet been slowed by what it gave.
            let theirs = their.dot(t.normal) + push * dt.value() / world.mass_at(t.other, t.at, t.normal);
            theirs - here.dot(t.normal)
        };
        let (speed, first) = new.iter().map(|t| (met(t), t)).max_by(|a, b| a.0.total_cmp(&b.0))?;
        if speed < SOFTEST {
            return None;
        }
        let theirs = world.mass_at(first.other, first.at, first.normal);
        let severity = surface(world, first.other).severity(MetersPerSecond::new(speed)).between(mass.value(), theirs);
        let squeezed = squeeze(touches);
        let event = ImpactEvent {
            segment,
            impulse_ns: new.iter().map(|t| t.force).sum::<DVec3>().length() * dt.value(),
            speed: MetersPerSecond::new(speed),
            severity,
            crush: Newtons::new(squeezed),
        };
        (event.severe() || event.impulse_ns > REPORTED_IMPULSE).then_some(event)
    }
}
