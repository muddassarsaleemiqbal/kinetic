//! Walking through water (`person-body-balance.md` §3, regimes ankle to chest; `docs/decisions.md` §637).
//!
//! The water drags on the leg that swings, off to one side of the foot that stands, and turns the body about it. The
//! ground's grip under one sole takes only so much of that: past it the standing foot spins on the bed and the next
//! step lands wherever the body has turned to. A wader therefore swings the legs slowly and slows down as the water
//! deepens or runs harder against them.

use kn_math::{DVec3, det};
use kn_person_motion::Cadence;
use kn_physics::World;
use kn_units::{Meters, MetersPerSecond};

use super::Ground;
use crate::rig::Person;

/// The depth by which a walk is all wading, m (estimate, §637): halfway up the shin.
const DEEP: f64 = 0.25;
/// The swinging leg's speed through still water over the walk's, on the mean over the swing (estimate, §637): the foot
/// goes two steps' length in a swing of 0.5 s of the step's 0.8.
const SWINGS: f64 = 3.2;
/// The most the depth times the square of the leg's speed through the water comes to, m³/s² (estimate, §637): about
/// 70 N on a leg 0.11 m across.
const HELD: f64 = 1.2;
/// The least pace waded at, m/s: held slower than this by the water, the person stands (estimate, §637).
const LEAST: f64 = 0.15;

/// The water a person wades in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Wading {
    /// Its depth where they are, m.
    depth: f64,
    /// Its current, world, m/s.
    current: DVec3,
}

impl Wading {
    /// `speed` along `heading` held to what the standing foot's grip lets the other leg swing at: a current that helps
    /// is not counted on.
    pub(super) fn pace(&self, heading: DVec3, speed: MetersPerSecond) -> MetersPerSecond {
        let with = self.current.dot(heading);
        let across = (self.current - heading * with).with_y(0.0).length();
        let most = HELD / self.depth - across * across;
        let v = if most > 0.0 { (det::sqrt(most) + det::min(with, 0.0)) / SWINGS } else { 0.0 };
        MetersPerSecond::new(if v < LEAST { 0.0 } else { det::min(speed.value(), v) })
    }
}

/// The step at `speed` for a person of stature `stature`, through the water they wade in if any.
pub(super) fn cadence(speed: MetersPerSecond, stature: Meters, wading: Option<Wading>) -> Cadence {
    let step = Cadence::at(speed, stature);
    wading.map_or(step, |w| step.waded(speed, w.depth / DEEP))
}

impl Person {
    /// The water the person stands or walks in, over `ground`, while [`Person::wet`] is called each step; none on dry
    /// land.
    pub(super) fn wading_now(&self, world: &World, ground: &impl Ground) -> Option<Wading> {
        let (water, step) = self.wading?;
        let (c, _) = self.centre_of_mass(world);
        let depth = water.level - ground.height(c.x, c.z);
        (world.steps() <= step + 1 && depth > 0.0).then_some(Wading { depth, current: water.current })
    }
}
