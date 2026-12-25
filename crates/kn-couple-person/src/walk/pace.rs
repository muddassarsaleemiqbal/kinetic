//! The pace a walk keeps (`docs/decisions.md` §503): on level ground the cadence is set for a little more than the speed
//! asked while the walk's own speed falls short of it.

use kn_math::{DVec3, det};
use kn_person_motion::gait::plan::Ground;
use kn_units::MetersPerSecond;

use super::{LEAST_RUN, Walk};
use crate::rig::Person;

/// The footfalls after which the walk's own speed is read for its pace (estimate, §503).
const PACE_FROM: u32 = 2;
/// The time over which the walk's own speed is low-passed, s: about two steps (estimate, §503).
const PACE_TIME: f64 = 1.0;
/// The most the cadence goes ahead of the walk's own speed on soft ground, m/s (tried with 0.15, 0.2, 0.25 and 0.3 in snow, §1226).
const PACE_AHEAD: f64 = 0.2;
/// How much faster the cadence is set than asked, over the shortfall of the walk's own speed (estimate, §503).
const PACE_GAIN: f64 = 3.0;
/// The fastest the cadence is set, over the speed asked (estimate, §503).
const PACE_MOST: f64 = 1.4;
/// The fastest the cadence is set by the pace, m/s (estimate, §503): past it the boost tipped the walk over (asked
/// 1.5 m/s, the cadence at 1.1 of it, fell; with no boost the walk reaches 1.31 m/s there and stands).
const PACE_FASTEST: f64 = 1.45;
/// The ground's grade, rise over run over a step ahead, under which the cadence follows the pace: slopes too, whose slowed walks
/// keep a cadence they cannot fill and tip over it, but no stair's (searched, §1500).
const PACE_LEVEL: f64 = 0.3;
/// The same in water: level ground only (estimate, §503).
const PACE_LEVEL_WET: f64 = 0.02;

impl Person {
    /// The speed the cadence is set for (`docs/decisions.md` §503): on level ground, once the walk is under way, the
    /// speed asked plus [`PACE_GAIN`] of what the walk's own speed (the centre of mass's along the heading, low-passed
    /// over [`PACE_TIME`]) falls short of it, at most [`PACE_MOST`] of it and [`PACE_FASTEST`]; elsewhere, and until the
    /// pace has been read over level ground for [`PACE_TIME`], the speed asked. The pace is read over level ground only,
    /// and moved on by a step of the world.
    pub(super) fn paced(
        &self,
        world: &kn_physics::World,
        walk: &mut Walk,
        (heading, speed): (DVec3, MetersPerSecond),
        ground: &impl Ground,
    ) -> MetersPerSecond {
        let (c, v) = self.centre_of_mass(world);
        let along = (v - self.support.velocity).dot(heading);
        // Level a step behind and a step ahead of the centre of mass.
        let run = det::max(walk.cadence.length.value(), LEAST_RUN);
        let height = |d: f64| {
            let p = c + heading * d;
            ground.height(p.x, p.z)
        };
        let rises = if self.is_buoyed(world) { PACE_LEVEL_WET } else { PACE_LEVEL };
        let level = [-run, run].iter().all(|d| (height(*d) - height(0.0)).abs() < rises * run);
        if walk.footfalls < PACE_FROM || !level {
            walk.pace = None;
            return speed;
        }
        let dt = world.settings().step.value();
        let k = 1.0 - det::exp(-dt / PACE_TIME);
        let (pace, read) = walk.pace.map_or((along, 0.0), |(p, t)| (p + (along - p) * k, t + dt));
        walk.pace = Some((pace, read));
        if read < PACE_TIME {
            return speed;
        }
        let asked = speed.value();
        // Held back by soft ground, the steps of a much faster walk than theirs land too far ahead and brake it further.
        if walk.drag > 0.0 && pace < asked - PACE_AHEAD {
            return MetersPerSecond::new(pace + PACE_AHEAD);
        }
        let most = det::max(asked, det::min(PACE_MOST * asked, PACE_FASTEST));
        MetersPerSecond::new(det::clamp(asked + PACE_GAIN * (asked - pace), asked, most))
    }
}
