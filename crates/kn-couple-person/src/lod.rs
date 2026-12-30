//! The crowd's near people in the world: the seam between `kn-person-crowd`'s levels and the bodies here
//! (`person-body-balance.md` §5, PER-08). The crowd decides each person's level; a promotion to the reduced body
//! (LOD1, [`crate::reduced`]) or the full body (LOD0, [`crate::Person`]) hands the person over as a [`Handoff`] (the
//! ground point under the centre of mass, its velocity, the heading and the gait's phase), and each tick the bodies
//! are reported back the same way, so every crossing carries the state across.
//!
//! - **Into a body.** The body is put where the hand-off says: the reduced body's centre of mass over its ground
//!   point; the full body spawned standing in quiet stance facing the heading and moved whole so its centre of mass
//!   stands over the ground point, then set moving at the hand-off's velocity, its joints at rest relative to one
//!   another. It walks on at the hand-off's velocity until [`Near::steer`] says where to: along their route, round
//!   the others and out of the vehicles' way, as the crowd's own walkers go. A full body turns to go there, at most
//!   1.3 m/s, the walk's measured range (`docs/decisions.md` §428).
//! - **The phase.** Neither body reads a gait phase from its feet yet: the seam carries the phase on at the walk's
//!   cadence (two steps a cycle) from the one it came in with, so it is continuous across every crossing.
//! - **Out of a body.** The body's last report is the crowd's state; the body is taken out of the world.
//!
//! People are kept in id order and stepped in it.

use core::f64::consts::{PI, TAU};

use kn_math::{DQuat, DVec3, det};
use kn_person_body::{Build, Layout, Segment};
use kn_person_crowd::{AgentId, Crowd, Handoff, Lod, RATE, Transition};
use kn_person_motion::Cadence;
use kn_person_motion::gait::Ground;
use kn_physics::{Pose, World};
use kn_units::{Meters, MetersPerSecond};
use rayon::prelude::*;

use crate::Person;
use crate::hold::Orders;
use crate::reduced::Reduced;
use crate::rig::SpawnError;

#[cfg(test)]
mod tests;

/// The fastest a full body is asked to walk, m/s (the walk's measured range, `docs/decisions.md` §428).
const FASTEST: f64 = 1.3;
/// The fastest a near person turns their heading, rad/s: a quarter turn in two seconds, two walking steps or three
/// (an estimate).
const TURNS: f64 = core::f64::consts::FRAC_PI_4;
/// Below this a body stands, m/s.
const STANDING: f64 = 0.1;
/// The least people a thread looks round for: a full body's look takes some 40 µs.
const ASIDE: usize = 2;

/// A near person's body.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub enum Body {
    /// LOD0: the fifteen segments.
    Full(Box<Person>),
    /// LOD1: one upright body.
    Reduced(Reduced),
}

/// A near person: who, their body, and what the seam carries for them.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Embodied {
    /// The crowd's id.
    pub id: AgentId,
    /// The body.
    pub body: Body,
    /// The heading they walk along, rad about +y from +x.
    heading: f64,
    /// The velocity they go at now, horizontal: their hand-off's, then what [`Near::steer`] says.
    goes: DVec3,
    /// The gait's phase, carried at the cadence.
    phase: f64,
    /// Their stature, m.
    stature: f64,
}

/// The worst seam over every crossing so far: in the ground point's position, m, the velocity, m/s, and the phase.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Seam {
    /// Crossings into or out of a body.
    pub crossings: u32,
    /// Crossings between the reduced and the full body.
    pub between: u32,
    /// The worst position seam, m.
    pub position: f64,
    /// The worst velocity seam, m/s.
    pub velocity: f64,
    /// The worst phase seam, of a cycle.
    pub phase: f64,
}

impl Seam {
    fn add(&mut self, before: &Handoff, after: &Handoff) {
        let flat = |v: DVec3| DVec3::new(v.x, 0.0, v.z);
        self.position = self.position.max((flat(after.position) - flat(before.position)).length());
        self.velocity = self.velocity.max((flat(after.velocity) - flat(before.velocity)).length());
        let d = (after.phase - before.phase).abs();
        self.phase = self.phase.max(d.min(1.0 - d));
    }
}

/// The near people: their bodies, in id order.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct Near {
    people: Vec<Embodied>,
    seam: Seam,
}

/// The heading's unit vector on the ground.
fn facing(heading: f64) -> DVec3 {
    DVec3::new(det::cos(heading), 0.0, det::sin(heading))
}

/// The ground's normal at `(x, z)`, from its heights 5 cm either side.
fn normal(ground: &impl Ground, x: f64, z: f64) -> DVec3 {
    let h = 0.05;
    let dx = (ground.height(x + h, z) - ground.height(x - h, z)) / (2.0 * h);
    let dz = (ground.height(x, z + h) - ground.height(x, z - h)) / (2.0 * h);
    DVec3::new(-dx, 1.0, -dz).normalize_or(DVec3::Y)
}

impl Embodied {
    /// Puts a person handed over as `h` into `world` at `lod` (full or reduced) in collision group `group`.
    ///
    /// # Errors
    ///
    /// A body the world refuses, or a level that has no body here.
    pub fn spawn(
        world: &mut World,
        id: AgentId,
        lod: Lod,
        h: &Handoff,
        ground: &impl Ground,
        group: u32,
    ) -> Result<Self, SpawnError> {
        let build = Build::REFERENCE;
        let flat = DVec3::new(h.velocity.x, 0.0, h.velocity.z);
        let body = match lod {
            Lod::Reduced => Body::Reduced(Reduced::spawn(world, build, h.position, flat, group)?),
            Lod::Full => Body::Full(Box::new(spawn_full(world, Layout::standing(build), h, flat, ground, group)?)),
            _ => return Err(SpawnError::Body),
        };
        Ok(Self { id, body, heading: h.heading, goes: flat, phase: h.phase, stature: build.stature().value() })
    }

    /// The level of its body.
    #[must_use]
    pub fn lod(&self) -> Lod {
        match self.body {
            Body::Full(_) => Lod::Full,
            Body::Reduced(_) => Lod::Reduced,
        }
    }

    /// Turns the heading towards the way they go, by `most` rad at the most.
    fn turn(&mut self, most: f64) {
        if self.goes.length() > STANDING {
            let to = det::atan2(self.goes.z, self.goes.x);
            let off = (to - self.heading + PI).rem_euclid(TAU) - PI;
            self.heading = (self.heading + off.clamp(-most, most) + PI).rem_euclid(TAU) - PI;
        }
    }

    /// The way they go as they look at the world as it stands, and carries the phase on a step of it: a full body's
    /// orders for that step, and none for a reduced body, which only pushes itself along.
    fn look(&mut self, world: &World, ground: &impl Ground) -> Option<Orders> {
        let dt = world.settings().step.value();
        // A full body goes on the way it faces or stands: it turns, and does not sidestep.
        let speed = match self.body {
            Body::Reduced(_) => self.goes.length(),
            Body::Full(_) => self.goes.dot(facing(self.heading)).max(0.0),
        };
        let orders = match &mut self.body {
            Body::Reduced(_) => None,
            Body::Full(p) => {
                let asked = if speed > STANDING { speed.min(FASTEST) } else { 0.0 };
                let posture = p.walking_posture(world, facing(self.heading), MetersPerSecond::new(asked), ground);
                Some(p.orders(world, posture))
            }
        };
        if speed > STANDING {
            let cadence = Cadence::at(MetersPerSecond::new(speed), Meters::new(self.stature));
            let cycle = 2.0 * cadence.time.value();
            if cycle > 0.0 {
                self.phase = (self.phase + dt / cycle).rem_euclid(1.0);
            }
        }
        orders
    }

    /// Sets the body's drives and forces for the next step of `world`, as `orders` have them.
    fn act(&mut self, world: &mut World, orders: Option<Orders>) {
        match (&mut self.body, orders) {
            (Body::Reduced(r), _) => r.walk(world, self.goes),
            (Body::Full(p), Some(orders)) => p.follow(world, orders),
            (Body::Full(_), None) => {}
        }
    }

    /// The body's state as a hand-off: the ground point under its centre of mass, its horizontal velocity, the
    /// heading it walks along and the carried phase.
    #[must_use]
    pub fn report(&self, world: &World, ground: &impl Ground) -> Option<Handoff> {
        let (position, velocity) = match &self.body {
            Body::Reduced(r) => r.state(world, ground)?,
            Body::Full(p) => {
                let (c, v) = p.centre_of_mass(world);
                (DVec3::new(c.x, ground.height(c.x, c.z), c.z), DVec3::new(v.x, 0.0, v.z))
            }
        };
        Some(Handoff { position, velocity, heading: self.heading, phase: self.phase })
    }

    /// Takes the body out of `world`.
    pub fn remove(&self, world: &mut World) {
        match &self.body {
            Body::Reduced(r) => r.remove(world),
            Body::Full(p) => {
                for s in Segment::ALL {
                    if let Some(b) = p.body(s) {
                        world.remove_body(b);
                    }
                }
            }
        }
    }
}

/// A full body handed over as `h`: spawned in quiet stance facing the heading, moved whole so its centre of mass
/// stands over the hand-off's ground point, and set moving at `velocity`.
pub(crate) fn spawn_full(
    world: &mut World,
    layout: Layout,
    h: &Handoff,
    velocity: DVec3,
    ground: &impl Ground,
    group: u32,
) -> Result<Person, SpawnError> {
    let turn = DQuat::from_rotation_y(-h.heading);
    let up = normal(ground, h.position.x, h.position.z);
    let person = Person::spawn(world, layout, Pose::new(h.position, turn), up, group)?;
    let (c, _) = person.centre_of_mass(world);
    let to = DVec3::new(h.position.x, ground.height(h.position.x, h.position.z), h.position.z);
    let from = DVec3::new(c.x, ground.height(c.x, c.z), c.z);
    let shift = to - from;
    let pelvis = person.body(Segment::Pelvis).ok_or(SpawnError::Body)?;
    let pose = world.pose(pelvis).ok_or(SpawnError::Body)?;
    world
        .teleport(pelvis, Pose { position: pose.position + shift, ..pose }, velocity, DVec3::ZERO)
        .map_err(|_| SpawnError::Body)?;
    Ok(person)
}

impl Near {
    /// No one near yet.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The near people, in id order.
    pub fn people(&self) -> impl Iterator<Item = &Embodied> {
        self.people.iter()
    }

    /// The worst seam so far.
    #[must_use]
    pub fn seam(&self) -> Seam {
        self.seam
    }

    /// How many are full and how many reduced.
    #[must_use]
    pub fn counts(&self) -> [usize; 2] {
        let full = self.people.iter().filter(|e| matches!(e.body, Body::Full(_))).count();
        [full, self.people.len() - full]
    }

    /// Carries out the crowd's level changes in order: a person leaving a body has it taken out; a person coming
    /// into one has it put in the world from their hand-off, in collision group `group(id)`; each crossing's seam
    /// is measured against the state the crowd held either side.
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub fn apply(
        &mut self,
        world: &mut World,
        changes: &[Transition],
        ground: &impl Ground,
        group: impl Fn(AgentId) -> u32,
    ) -> Result<(), SpawnError> {
        for t in changes {
            let had = matches!(t.from, Lod::Full | Lod::Reduced);
            let gets = matches!(t.to, Lod::Full | Lod::Reduced);
            if !had && !gets {
                continue;
            }
            if had && let Some(i) = self.people.iter().position(|e| e.id == t.id) {
                let gone = self.people.remove(i);
                if let Some(now) = gone.report(world, ground) {
                    self.seam.add(&now, &t.before);
                }
                gone.remove(world);
            }
            if gets {
                let e = Embodied::spawn(world, t.id, t.to, &t.after, ground, group(t.id))?;
                if let Some(now) = e.report(world, ground) {
                    self.seam.add(&t.after, &now);
                }
                let at = self.people.partition_point(|p| p.id < t.id);
                self.people.insert(at, e);
            }
            self.seam.crossings += 1;
            if had && gets {
                self.seam.between += 1;
            }
        }
        Ok(())
    }

    /// Sets every near body's drives for the next step: all look at the world side by side, then each sets their own, in
    /// id order (decisions §1380).
    pub fn control(&mut self, world: &mut World, ground: &(impl Ground + Sync)) {
        let look = |e: &mut Embodied| e.look(world, ground);
        let orders: Vec<_> = self.people.par_iter_mut().with_min_len(ASIDE).map(look).collect();
        for (e, orders) in self.people.iter_mut().zip(orders) {
            e.act(world, orders);
        }
    }

    /// Reports every near body to `crowd`, before its next tick.
    pub fn report(&self, world: &World, ground: &impl Ground, crowd: &mut Crowd) {
        for e in &self.people {
            if let Some(h) = e.report(world, ground) {
                crowd.report(e.id, h);
            }
        }
    }

    /// Has every near body go along its route, round the others and out of the vehicles' way, as `crowd` has its own
    /// walkers do, by where it was reported last: once a tick of the crowd's.
    pub fn steer(&mut self, crowd: &Crowd, ground: &(impl Ground + Sync)) {
        for e in &mut self.people {
            if let Some(goes) = crowd.steers(e.id, ground) {
                e.goes = goes;
                e.turn(TURNS / f64::from(RATE));
            }
        }
    }
}
