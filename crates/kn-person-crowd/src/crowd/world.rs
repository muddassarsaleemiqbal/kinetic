//! The crowd: everyone, stepped at 30 Hz.

use kn_math::{DVec3, det};
use kn_person_motion::gait::Ground;
use rayon::prelude::*;

use super::agent::{Agent, AgentId, Drift, Handoff, Transition, advance, heading};
use crate::grid::Grid;
use crate::lod::{Lod, LodPolicy};
use crate::routes::{Plan, Route};
use crate::social_force::{Params, drive, repulsion};
use crate::vehicles::{Vehicle, give_way};

mod levels;
mod room;

pub use room::BREADTH;

/// The kinematic tier's rate, Hz: every eighth 240 Hz step (`person-body-balance.md` §5).
pub const RATE: u32 = 30;
/// How far behind or ahead of their schedule a walker closes per second, 1/s (estimate, §464).
const CATCH_UP: f64 = 0.5;
/// The fastest a walker goes, over their schedule's speed: Helbing & Molnár's `v_max = 1.3 v⁰`.
const FASTEST: f64 = 1.3;
/// The distance either side of a walker over which the ground's slope is read, m.
const SLOPE_SPAN: f64 = 0.5;

/// Everyone in the crowd. Agents are dense by [`AgentId`]; every loop runs in id order, and the kinematic tier's
/// forces are summed per walker in the grid's fixed order, so the result is the same on any number of threads.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Crowd {
    routes: Vec<Route>,
    agents: Vec<Agent>,
    policy: LodPolicy,
    params: Params,
    ticks: u64,
    live: Vec<usize>,
    grid: Grid,
    next: Vec<Handoff>,
    pending: Vec<(usize, Lod, Handoff, f64)>,
    /// The vehicles about them, as they were told last.
    #[serde(default)]
    vehicles: Vec<Vehicle>,
}

/// A whole tick count as seconds.
fn seconds(ticks: u64) -> f64 {
    let hi = f64::from(u32::try_from(ticks >> 32).unwrap_or(u32::MAX));
    let lo = f64::from(u32::try_from(ticks & 0xffff_ffff).unwrap_or(0));
    (hi * 4_294_967_296.0 + lo) / f64::from(RATE)
}

/// Tobler's hiking function over its value on the flat, `e^(−3.5 (|S + 0.05| − 0.05))` for slope `S` (Tobler,
/// "Three presentations on geographical analysis and modeling", NCGIA 93-1, 1993).
fn tobler(slope: f64) -> f64 {
    det::exp(-3.5 * ((slope + 0.05).abs() - 0.05))
}

impl Crowd {
    /// A crowd of everyone in `plans` on `routes`, all statistical at time zero, their gait phases spread by id;
    /// [`Crowd::tick`] brings the near ones in.
    #[must_use]
    pub fn new(routes: Vec<Route>, plans: &[Plan], policy: LodPolicy) -> Self {
        let agents = plans
            .iter()
            .enumerate()
            .map(|(i, plan)| Agent {
                plan: *plan,
                lod: Lod::Statistical,
                state: Handoff {
                    phase: super::agent::wrap(0.618_033_988_75 * f64::from(u32::try_from(i).unwrap_or(0))),
                    ..Handoff::default()
                },
                drift: Drift::default(),
                since: 0.0,
            })
            .collect();
        Self {
            routes,
            agents,
            policy,
            params: Params::HELBING_MOLNAR,
            ticks: 0,
            live: Vec::new(),
            grid: Grid::new(Params::HELBING_MOLNAR.reach),
            next: Vec::new(),
            pending: Vec::new(),
            vehicles: Vec::new(),
        }
    }

    /// Tells them of the vehicles about them, before a tick: they give way to these until told of others.
    pub fn set_vehicles(&mut self, vehicles: impl IntoIterator<Item = Vehicle>) {
        self.vehicles.clear();
        self.vehicles.extend(vehicles);
    }

    /// The vehicles they give way to.
    #[must_use]
    pub fn vehicles(&self) -> &[Vehicle] {
        &self.vehicles
    }

    /// The velocity at which someone whose body is stepped elsewhere goes now, by where it was reported last: the one
    /// a kinematic walker there would come to, along their route, round the others and giving way to the vehicles.
    /// None for no such person.
    #[must_use]
    pub fn steers(&self, id: AgentId, ground: &(impl Ground + Sync)) -> Option<DVec3> {
        let me = usize::try_from(id.0).ok()?;
        let a = self.agents.get(me)?;
        let (go, push) = self.about().means(a, me, ground, self.time());
        Some((go + push * self.params.relaxation).clamp_length_max(FASTEST * a.plan.schedule.speed))
    }

    /// What a walker's step reads of the others.
    fn about(&self) -> About<'_> {
        let Self { agents, routes, grid, params, vehicles, .. } = self;
        About { agents, routes, grid, params, vehicles }
    }

    /// The crowd's time, s.
    #[must_use]
    pub fn time(&self) -> f64 {
        seconds(self.ticks)
    }

    /// How many people there are.
    #[must_use]
    pub fn len(&self) -> usize {
        self.agents.len()
    }

    /// Whether the crowd is empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.agents.is_empty()
    }

    /// A person's level.
    #[must_use]
    pub fn lod(&self, id: AgentId) -> Option<Lod> {
        self.agent(id).map(|a| a.lod)
    }

    /// How many people are at each level: full, reduced, kinematic, statistical.
    #[must_use]
    pub fn counts(&self) -> [usize; 4] {
        let mut n = [0; 4];
        for a in &self.agents {
            let i = match a.lod {
                Lod::Full => 0,
                Lod::Reduced => 1,
                Lod::Kinematic => 2,
                Lod::Statistical => 3,
            };
            if let Some(c) = n.get_mut(i) {
                *c += 1;
            }
        }
        n
    }

    fn agent(&self, id: AgentId) -> Option<&Agent> {
        usize::try_from(id.0).ok().and_then(|i| self.agents.get(i))
    }

    /// A person's state now on `ground`: live for the kinematic tier, the body's last report for full and reduced,
    /// analytic for the statistical tier.
    #[must_use]
    pub fn state(&self, id: AgentId, ground: &impl Ground) -> Option<Handoff> {
        let a = self.agent(id)?;
        Some(match a.lod {
            Lod::Statistical => {
                let route = self.routes.get(a.plan.route)?;
                a.statistical(route, self.time(), |x, z| ground.height(x, z))
            }
            _ => a.state,
        })
    }

    /// Reports a full or reduced person's body, as `kn-couple-person` steps it, before the next tick.
    pub fn report(&mut self, id: AgentId, body: Handoff) {
        if let Some(a) = usize::try_from(id.0).ok().and_then(|i| self.agents.get_mut(i))
            && matches!(a.lod, Lod::Full | Lod::Reduced)
        {
            a.state = body;
        }
    }

    /// One 30 Hz tick with the player at `observer`: the kinematic tier stepped by social forces, then the levels
    /// checked (the kinematic, reduced and full each tick, the statistical a thirtieth of them each tick, so each once
    /// a second). The changes of level are pushed to `changes` in id order; a promotion to reduced or full hands
    /// the person to `kn-couple-person` with its `after` state.
    pub fn tick(&mut self, observer: DVec3, ground: &(impl Ground + Sync), changes: &mut Vec<Transition>) {
        self.step_kinematic(ground);
        self.ticks += 1;
        self.check_levels(observer, ground, changes);
    }

    /// The kinematic tier's step: forces from a read-only snapshot in parallel, then each walker integrated.
    fn step_kinematic(&mut self, ground: &(impl Ground + Sync)) {
        let t = self.time();
        let h = 1.0 / f64::from(RATE);
        self.live.clear();
        self.live.extend(self.agents.iter().enumerate().filter(|(_, a)| a.lod != Lod::Statistical).map(|(i, _)| i));
        let agents = &self.agents;
        self.grid.rebuild(self.live.iter().filter_map(|i| agents.get(*i).map(|a| (*i, a.state.position))));
        let mut next = core::mem::take(&mut self.next);
        let about = self.about();
        self.live
            .par_iter()
            .map(|i| match agents.get(*i) {
                Some(a) if a.lod == Lod::Kinematic => about.walk(a, *i, ground, t, h),
                Some(a) => a.state,
                None => Handoff::default(),
            })
            .collect_into_vec(&mut next);
        self.next = next;
        for (i, s) in self.live.iter().zip(&self.next) {
            if let Some(a) = self.agents.get_mut(*i)
                && a.lod == Lod::Kinematic
            {
                a.state = *s;
            }
        }
        self.make_room();
        for i in &self.live {
            if let Some(a) = self.agents.get_mut(*i).filter(|a| a.lod == Lod::Kinematic) {
                a.state.position.y = ground.height(a.state.position.x, a.state.position.z);
            }
        }
    }
}

/// What a walker's step reads of the others.
struct About<'c> {
    agents: &'c [Agent],
    routes: &'c [Route],
    grid: &'c Grid,
    params: &'c Params,
    vehicles: &'c [Vehicle],
}

impl About<'_> {
    /// Where person `a`, the `me`th, means to go at time `t` and the pushes on them, m/s²: the drive towards their
    /// schedule (slowed by the slope's Tobler factor, with a catch-up towards the scheduled point), out of the
    /// vehicles' way, and the pushes of everyone within reach in the grid's order.
    fn means(&self, a: &Agent, me: usize, ground: &(impl Ground + Sync), t: f64) -> (DVec3, DVec3) {
        let s = a.state;
        let fastest = FASTEST * a.plan.schedule.speed;
        let (aim, aim_v) = self.routes.get(a.plan.route).map_or((s.position, DVec3::ZERO), |r| a.plan.at(r, t));
        let along = if aim_v.length() > 1e-9 { aim_v.normalize() } else { DVec3::ZERO };
        let rise = ground.height(s.position.x + along.x * SLOPE_SPAN, s.position.z + along.z * SLOPE_SPAN)
            - ground.height(s.position.x - along.x * SLOPE_SPAN, s.position.z - along.z * SLOPE_SPAN);
        let slope = if along == DVec3::ZERO { 0.0 } else { rise / (2.0 * SLOPE_SPAN) };
        let gap = DVec3::new(aim.x - s.position.x, 0.0, aim.z - s.position.z);
        let mut desired = aim_v * tobler(slope) + gap * CATCH_UP;
        let len = desired.length();
        if len > fastest {
            desired *= fastest / len;
        }
        let facing = DVec3::new(det::cos(s.heading), 0.0, det::sin(s.heading));
        let (go, mut push) = give_way(s.position, desired, fastest, self.vehicles);
        self.grid.near(s.position, |j| {
            if let Some(b) = self.agents.get(j).filter(|_| j != me) {
                push += repulsion(s.position - b.state.position, b.state.velocity, facing, self.params);
            }
        });
        (go, DVec3::new(push.x, 0.0, push.z))
    }

    /// One kinematic walker's next state: a semi-implicit step of `h` capped at 1.3 times the schedule's speed, and the
    /// ground's height.
    fn walk(&self, a: &Agent, me: usize, ground: &(impl Ground + Sync), t: f64, h: f64) -> Handoff {
        let s = a.state;
        let fastest = FASTEST * a.plan.schedule.speed;
        let (go, push) = self.means(a, me, ground, t);
        let accel = drive(go, s.velocity, self.params) + push;
        let mut velocity = s.velocity + DVec3::new(accel.x, 0.0, accel.z) * h;
        let speed = velocity.length();
        if speed > fastest {
            velocity *= fastest / speed;
        }
        let mut position = s.position + velocity * h;
        position.y = ground.height(position.x, position.z);
        Handoff {
            position,
            velocity,
            heading: heading(velocity, s.heading),
            phase: advance(s.phase, velocity, a.plan.stature, h),
        }
    }
}
