//! The reduced tree of a vehicle far away (`docs/design/lod-mechanical.md` §5; plan 1.38): one body for its frame, and
//! for each wheel one travel and one spin, in place of the arms, struts, knuckles and rods between them.
//!
//! [`ReducedTree::of`] works it out from the vehicle's own bodies and joints, whatever its suspension is:
//!
//! - **Travel.** Each wheel slides the way its linkage carries it from where the vehicle stands: across the vehicle as
//!   the point the road pushes it at goes, not its hub, so that the road's side force lifts the frame as the linkage has it do
//!   (its roll centre: Gillespie, *Fundamentals of Vehicle Dynamics*, SAE 1992, chapter 7). The force along it is the
//!   linkage's own at each travel, by virtual work (`linkage/give.rs`); what another wheel's travel adds (an anti-roll
//!   bar, a rigid axle) goes with it. The linkage's path bends where the slide goes straight, so the side force lifts
//!   the frame more or less as the wheel travels: that difference goes on the slide too, as does what the wheel's load
//!   does by coming in to the side of a wheel that leans as it travels ([`Wheel::crown`]).
//! - **Mass.** Each travel carries the mass its parts have in it, by their kinetic energy (Guyan, "Reduction of
//!   stiffness and mass matrices", *AIAA Journal* 3(2), 1965), as a load on the wheel's carrier; what is left of the
//!   parts' mass, centre and inertia is a load on the frame. An arm hinged at the frame has a third of its mass in its
//!   wheel's travel but half its weight: the difference goes on the slide as a force.
//! - **Everything held is the frame's.** A steering rack, a door, a boom that stands still is locked or named as held;
//!   a function that moves keeps its joint.
//!
//! [`ReducedTree::reduce`] makes the exchange in the world and [`ReducedTree::restore`] undoes it, the linkage's parts
//! where the wheels' travels then put them. The frame, the wheels, the wheels' hinges and the bodies those hang from are
//! the same bodies and joints throughout, so the tyres, drives and whatever watches them go on
//! (`kn_physics::World::swap_out`).

mod compile;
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
    /// Joints of its suspension that stand still, whatever holds them: a steering rack's slide.
    pub held: Vec<JointId>,
}

/// A wheel of a [`Vehicle`].
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wheel {
    /// The hinge it turns on.
    pub hub: JointId,
    /// How far under the hinge the road's side force acts on it: its tyre's rolling radius.
    pub radius: Meters,
    /// How far aside its load comes in, toward the side it leans to, for each radian it leans: its tyre's crown rolls over
    /// on the road (`kn_tyre::patch::Crown::lateral_load`). None for a wheel that carries its load under its middle.
    #[serde(default)]
    pub crown: Meters,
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
    /// The way along its wheel's axle across the vehicle that its hinge's load pushes it, in the vehicle's axes, and how
    /// much more its wheel goes that way at each travel, m a metre, than its straight slide.
    across: DVec3,
    bend: Table,
    /// The way up its hinge's load pushes it, in the vehicle's axes, and what of that load at each travel pushes on along the
    /// slide: its wheel leans as it travels, and so its load comes in to the side of it ([`Wheel::crown`]).
    #[serde(default)]
    above: DVec3,
    #[serde(default)]
    rolls: Table,
    /// What its parts weigh in its travel past the load on its carrier, a force for each m/s² along the frame's axes, kg.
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
}

/// What a vehicle becomes far away.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ReducedTree {
    frame: BodyId,
    groups: Vec<Group>,
    struts: Vec<Strut>,
    ties: Vec<Tie>,
    /// While it stands in for the vehicle: what the world gave out, the slides, and where each group's parts stood.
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
