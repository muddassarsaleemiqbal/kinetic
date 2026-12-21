//! One person in the crowd, and what crosses a level boundary.

use kn_math::{DVec3, det};
use kn_person_motion::Cadence;
use kn_units::{Meters, MetersPerSecond};

use crate::lod::Lod;
use crate::routes::{Plan, Route};

/// The time constant over which a statistical citizen's offset from their schedule dies away, s: long enough to be
/// unseen past 300 m, short enough that a citizen is back on their schedule within a few minutes (estimate,
/// `docs/decisions.md` §464).
pub(crate) const DRIFT: f64 = 20.0;
/// Below this speed a walker stands and the gait's phase holds, m/s.
const STANDING: f64 = 0.1;

/// A person's dense index in the crowd, fixed for the crowd's life.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct AgentId(pub u32);

/// What crosses a level boundary: the ground point under the body's centre of mass, its velocity on the ground, the
/// heading (radians about +y from +x) and the gait's phase in [0, 1).
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Handoff {
    /// The ground point under the centre of mass.
    pub position: DVec3,
    /// The velocity over the ground.
    pub velocity: DVec3,
    /// The heading.
    pub heading: f64,
    /// The gait cycle's phase, [0, 1).
    pub phase: f64,
}

/// A change of level, with the state either side of it at the same instant: equal, for a seamless crossing.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Transition {
    /// Who.
    pub id: AgentId,
    /// From which level.
    pub from: Lod,
    /// To which.
    pub to: Lod,
    /// The state as the old level held it.
    pub before: Handoff,
    /// The state the new level starts from.
    pub after: Handoff,
}

/// A statistical citizen's offset from their schedule, dying away critically damped: `d(τ) = (a + b τ) e^(−τ/T)`,
/// so at demotion both the position and the velocity carry on from the kinematic tier.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Drift {
    a: DVec3,
    b: DVec3,
}

impl Drift {
    /// The drift that starts at offset `d0` moving at `v0`.
    pub(crate) fn from(d0: DVec3, v0: DVec3) -> Self {
        Self { a: d0, b: v0 + d0 / DRIFT }
    }

    /// The drift's six numbers' bits, for a state hash.
    pub(crate) fn bits(&self) -> [u64; 6] {
        [self.a.x, self.a.y, self.a.z, self.b.x, self.b.y, self.b.z].map(f64::to_bits)
    }

    /// The offset and its velocity `tau` seconds on.
    pub(crate) fn at(&self, tau: f64) -> (DVec3, DVec3) {
        let fall = det::exp(-tau.max(0.0) / DRIFT);
        let d = self.a + self.b * tau;
        (d * fall, (self.b - d / DRIFT) * fall)
    }
}

/// One person: their plan, level, and the state their level keeps.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Agent {
    pub plan: Plan,
    pub lod: Lod,
    /// Kinematic: the live state. Full or reduced: the body's last reported state. Statistical: the state at
    /// [`Agent::since`], whose phase and heading the analytic state carries on from.
    pub state: Handoff,
    /// Statistical: the offset from the schedule at demotion, dying away.
    pub drift: Drift,
    /// Statistical: when the drift started, s.
    pub since: f64,
}

/// A full gait cycle's time at `speed` for `stature`: two steps by `kn-person-motion`'s walk ratio.
pub(crate) fn cycle(speed: f64, stature: Meters) -> f64 {
    2.0 * Cadence::at(MetersPerSecond::new(speed), stature).time.value()
}

/// `phase + advance` in [0, 1).
pub(crate) fn wrap(phase: f64) -> f64 {
    phase - phase.floor()
}

/// The heading of `velocity`, or `keep` when standing.
pub(crate) fn heading(velocity: DVec3, keep: f64) -> f64 {
    if det::hypot(velocity.x, velocity.z) > STANDING { det::atan2(velocity.z, velocity.x) } else { keep }
}

/// The gait's phase advanced over `h` seconds at `velocity`.
pub(crate) fn advance(phase: f64, velocity: DVec3, stature: Meters, h: f64) -> f64 {
    let speed = det::hypot(velocity.x, velocity.z);
    if speed > STANDING { wrap(phase + h / cycle(speed, stature)) } else { phase }
}

impl Agent {
    /// The statistical state at time `t` on `route` with the ground's height `y` at the analytic point given by
    /// `ground`: the schedule's point plus the dying drift; the phase carried on by the time walked since.
    pub(crate) fn statistical(&self, route: &Route, t: f64, ground: impl Fn(f64, f64) -> f64) -> Handoff {
        let (p, v) = self.plan.at(route, t);
        let (d, dv) = self.drift.at(t - self.since);
        let mut position = p + DVec3::new(d.x, 0.0, d.z);
        position.y = ground(position.x, position.z);
        let velocity = DVec3::new(v.x + dv.x, 0.0, v.z + dv.z);
        let walked = self.plan.schedule.walking_between(self.since, t, route.length());
        let phase = wrap(self.state.phase + walked / cycle(self.plan.schedule.speed, self.plan.stature));
        Handoff { position, velocity, heading: heading(velocity, self.state.heading), phase }
    }

    /// Becomes statistical at time `t` from the state `from` on `route`.
    pub(crate) fn demote(&mut self, route: &Route, t: f64, from: Handoff) {
        let (p, v) = self.plan.at(route, t);
        let d0 = DVec3::new(from.position.x - p.x, 0.0, from.position.z - p.z);
        let v0 = DVec3::new(from.velocity.x - v.x, 0.0, from.velocity.z - v.z);
        self.drift = Drift::from(d0, v0);
        self.since = t;
        self.state = from;
        self.lod = Lod::Statistical;
    }
}
