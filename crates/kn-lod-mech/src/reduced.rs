//! The reduced tree of a vehicle far away (`docs/design/lod-mechanical.md` §5; plan 1.38): one body for its frame, and
//! for each wheel one travel and one spin, in place of the arms, struts, knuckles and rods between them.
//!
//! [`ReducedTree::of`] works it out from the vehicle's own bodies and joints, whatever its suspension is:
//!
//! - **Travel.** Each wheel slides the way its linkage carries it from where the vehicle stands: across the vehicle as
//!   the point the road pushes it at goes, not its hub, so that the road's side force lifts the frame as the linkage
//!   has it do (its roll centre: Gillespie, *Fundamentals of Vehicle Dynamics*, SAE 1992, chapter 7). The force along
//!   it is the linkage's own at each travel, by virtual work (`linkage/give.rs`); what another wheel's travel adds (an
//!   anti-roll bar, a rigid axle) goes with it.
//! - **The road's work.** The linkage's path bends where the slide goes straight, and turns the wheel's carrier as it
//!   travels. What the wheel's load at its hinge, force and moment, does along that past what it does along the slide
//!   goes on the slide too: a side force lifts the frame more or less as the wheel travels, a brake holds the nose up
//!   or lets it dive (Gillespie, chapter 7), a wheel that leans has its load come in to its side.
//! - **Lean.** The carrier stands on its slide as the linkage has it at its travel, its camber and its toe with it
//!   ([`Path`]), so that a car leaning in a bend has its wheels no farther over than the whole one's are.
//! - **Mass.** Each travel carries the mass its parts have in it, by their kinetic energy (Guyan, "Reduction of
//!   stiffness and mass matrices", *AIAA Journal* 3(2), 1965), as a load on the wheel's carrier; what is left of the
//!   parts' mass, centre and inertia is a load on the frame. An arm hinged at the frame has a third of its mass in its
//!   wheel's travel but half its weight: the difference goes on the slide as a force.
//! - **Everything held is the frame's.** A steering rack, a door, a boom that stands still is locked or named as held;
//!   a function that moves keeps its joint.
//! - **Steering.** A held rack or steering arm still moves as its own drive has it: where it stands sets how each
//!   wheel's carrier stands on its slide, by the linkage's own geometry, and what the road does to the wheels comes
//!   back to it by virtual work (`steer.rs`).
//!
//! [`ReducedTree::reduce`] makes the exchange in the world and [`ReducedTree::restore`] undoes it, the linkage's parts
//! where the wheels' travels then put them. The frame, the wheels, the wheels' hinges and the bodies those hang from are
//! the same bodies and joints throughout, so the tyres, drives and whatever watches them go on
//! (`kn_physics::World::swap_out`).

mod compile;
mod steer;
mod swap;

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalRowId, JointError, JointId, Pose, SwapError, Swapped};
use kn_units::Meters;

use crate::linkage::Linkage;

/// A vehicle, as its reduced tree is made from it.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Vehicle {
    /// Its frame.
    pub frame: BodyId,
    /// Its wheels.
    pub wheels: Vec<Wheel>,
    /// Joints of its suspension that nothing its wheels do moves, whatever holds them: a steering rack's slide, which
    /// steers its wheels while it is reduced as it does while it is whole.
    pub held: Vec<JointId>,
}

/// A wheel of a [`Vehicle`].
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wheel {
    /// The hinge it turns on.
    pub hub: JointId,
    /// How far under the hinge the road's side force acts on it: its tyre's rolling radius.
    pub radius: Meters,
}

/// Why a vehicle has no reduced tree, or could not be exchanged for it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReduceError {
    /// A hub is not an unbroken joint between a wheel and what hangs from the frame.
    NotAHub(JointId),
    /// The linkage of this hub does not let it travel up and down, or its joints do not meet.
    NoTravel(JointId),
    /// It is reduced already, or was not.
    Not,
    /// The world refused the exchange.
    Swap(SwapError),
    /// The world refused a slide's spring.
    Spring(JointError),
}

/// One wheel's travel.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Strut {
    /// The hinge its wheel turns on, and the body that hinge is on.
    hub: JointId,
    carrier: BodyId,
    /// 1 where the hinge's load is the one on that body, −1 where it is the one on the wheel.
    #[serde(default)]
    sign: f64,
    /// Where the hinge is on it, in its frame.
    point: DVec3,
    /// The way it travels, a unit vector in the vehicle's frame, and what reads its travel off its hinge's place.
    axis: DVec3,
    reads: DVec3,
    /// Its travel where its spring's straight line pushes nothing, m, and that line's stiffness and damping.
    free: f64,
    stiffness: f64,
    damping: f64,
    /// The linkage's push at evenly spaced travels.
    push: Table,
    /// How its wheel's carrier goes as it travels.
    path: Path,
    /// What its parts weigh in its travel past the load on its carrier, a force for each m/s² along the frame's axes,
    /// kg.
    lean: DVec3,
    /// The mass its parts have in its travel past its carrier's own, kg: less than none for a carrier that turns on a
    /// hinge of the frame's.
    load: f64,
}

/// A function given at evenly spaced points.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
struct Table {
    first: f64,
    step: f64,
    values: Vec<f64>,
}

impl Table {
    /// Its value at `x`, held at its ends.
    fn at(&self, x: f64) -> f64 {
        let mut left = self.first;
        for pair in self.values.windows(2) {
            if let [a, b] = *pair
                && x < left + self.step
            {
                return a + (b - a) * kn_math::det::max((x - left) / self.step, 0.0);
            }
            left += self.step;
        }
        self.values.last().copied().unwrap_or(0.0)
    }

    /// How fast it falls about `x`, over a point's spacing either side.
    fn fall(&self, x: f64) -> f64 {
        (self.at(x - self.step) - self.at(x + self.step)) / (2.0 * self.step)
    }

    /// Its last point.
    fn end(&self) -> f64 {
        self.values.iter().skip(1).fold(self.first, |x, _| x + self.step)
    }
}

/// How a wheel's carrier goes as its wheel travels, at evenly spaced travels, in the vehicle's axes.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
struct Path {
    first: f64,
    step: f64,
    at: Vec<Stand>,
}

/// A wheel's carrier at one travel.
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
struct Stand {
    /// How far it has turned from where the vehicle stood, as a rotation vector, and how far its hinge is off the
    /// slide's line there, m.
    lean: DVec3,
    aside: DVec3,
    /// How it turns, rad a metre of travel, and how much more its hinge goes each way than along the slide, m a metre.
    spin: DVec3,
    strays: DVec3,
}

impl Path {
    /// How it stands at travel `x`, held at its ends.
    fn at(&self, x: f64) -> Stand {
        let mut left = self.first;
        for pair in self.at.windows(2) {
            if let [a, b] = pair
                && x < left + self.step
            {
                let share = kn_math::det::max((x - left) / self.step, 0.0);
                let mix = |of: fn(&Stand) -> DVec3| of(a) + (of(b) - of(a)) * share;
                return Stand {
                    lean: mix(|s| s.lean),
                    aside: mix(|s| s.aside),
                    spin: mix(|s| s.spin),
                    strays: mix(|s| s.strays),
                };
            }
            left += self.step;
        }
        self.at.last().copied().unwrap_or_default()
    }
}

/// What one wheel's travel does to another's force: an anti-roll bar's or a rigid axle's.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
struct Tie {
    /// The wheel pushed, and the wheel whose travel past `from` pushes it.
    on: usize,
    by: usize,
    from: f64,
    stiffness: f64,
    damping: f64,
}

/// One linkage and the bodies its parts are, with the struts of its hubs.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Group {
    linkage: Linkage,
    bodies: Vec<BodyId>,
    struts: Vec<usize>,
    /// The held joints that steer it.
    #[serde(default)]
    steers: Vec<Steer>,
}

/// A held joint that carries one end of some of a linkage's own: a steering rack's slide, a steering arm's hinge.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Steer {
    joint: JointId,
    /// How far along or round it was where the linkage was read, m or rad, and how far it was where the linkage's parts
    /// were last put.
    read: f64,
    set: f64,
    /// Its axis, and for a hinge a point on it, in the frame's axes.
    axis: DVec3,
    about: Option<DVec3>,
    /// The linkage's joints it carries an end of: each one's number, and whether that end is its parent's.
    pins: Vec<(usize, bool)>,
    /// How each hub of the linkage goes with it where it is set: its carrier's turn and its hinge's way, for each metre
    /// or radian.
    arms: Vec<(DVec3, DVec3)>,
    /// What gives it its wheels' load, and how much that is now, N or N·m.
    felt: Option<(ExternalRowId, f64)>,
}

/// What a vehicle becomes far away.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ReducedTree {
    frame: BodyId,
    groups: Vec<Group>,
    struts: Vec<Strut>,
    ties: Vec<Tie>,
    /// While it stands in for the vehicle: what the world gave out, the slides, and where each group's parts stood, its
    /// steering as it is set.
    out: Option<Out>,
}

/// The parts taken out.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Out {
    swapped: Swapped,
    slides: Vec<JointId>,
    /// Each slide's spring: its row, and the stiffness it is set to now.
    springs: Vec<(ExternalRowId, f64)>,
    stood: Vec<Vec<Pose>>,
    /// How each wheel's carrier leans past that where it is held on its slide now ([`Stand::lean`]).
    leant: Vec<DVec3>,
}

impl Strut {
    /// Where its load is on its carrier: at its hinge, but what it takes off the carrier's own mass at the carrier's
    /// centre, where that is.
    fn load_at(&self) -> DVec3 {
        if self.load > 0.0 { self.point } else { DVec3::ZERO }
    }
}

impl ReducedTree {
    /// Whether it stands in for its vehicle now.
    #[must_use]
    pub fn is_reduced(&self) -> bool {
        self.out.is_some()
    }

    /// The bodies it does without: the linkages' parts but the wheels' carriers.
    #[must_use]
    pub fn spared(&self) -> Vec<BodyId> {
        let carries = |b: &BodyId| self.struts.iter().any(|s| s.carrier == *b);
        self.groups.iter().flat_map(|g| g.bodies.iter().copied()).filter(|b| !carries(b)).collect()
    }

    /// Each wheel's hinge and its suspension's stiffness and damping where the vehicle stood as this was made, N/m and
    /// N·s/m along its travel.
    #[must_use]
    pub fn rates(&self) -> Vec<(JointId, kn_units::NewtonsPerMeter, kn_units::NewtonSecondsPerMeter)> {
        let rate = |s: &Strut| {
            let (k, c) = (kn_units::NewtonsPerMeter::new(s.stiffness), kn_units::NewtonSecondsPerMeter::new(s.damping));
            (s.hub, k, c)
        };
        self.struts.iter().map(rate).collect()
    }
}

#[cfg(test)]
mod tests;
