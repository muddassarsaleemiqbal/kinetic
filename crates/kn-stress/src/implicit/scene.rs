//! Default articulated-machine scenes stepped on `kn-implicit` (P3) with linearly implicit secant networks (P2),
//! supporting single machines (`A-machine`, `A-monster`), whole-frame parallel fleets (`B-fleet`), and mixed worlds
//! (`F-everything`).

mod given;
mod save;
mod tiers;
pub(crate) use tiers::{ParkedRig, SavedIsland};

use std::sync::{Mutex, PoisonError};
use std::time::Instant;

use kn_couple::Line;
use kn_implicit::{Settings, Solver};
use kn_math::DVec3;
use kn_net::Settings as NetSettings;
use kn_physics::{JointKind, Material, Pose, Shape};

use super::model::{self, Map, View};
use crate::archipelago::Island;
use crate::hash::Hasher;
use crate::readings::Readings;
use crate::scene::{Info, Metrics, Scene};
use crate::scenes::hydraulics::{self, Rig240};
use crate::scenes::machine::{Machine, coupled_world};
use crate::scenes::pickups::One as PickupOne;
use crate::scenes::vehicle::train::{Train, WAGONS};
use crate::stage::{Split, Stage};
use crate::{Coupled, Part, time_of};

/// What drives an [`ImplicitIsland`]'s network controls and status readout.
enum Driver {
    Crane {
        machine: Machine,
        watch: (usize, usize),
    },
    Hydraulics(Rig240),
    Pickup(PickupOne),
    Train(Box<Train>),
    /// Whoever holds the island works its controls ([`ImplicitIsland::carry_on`]).
    Given,
}

/// One articulated mechanism stepped by `kn-implicit` with its coupled hydraulic network using P2 linear + secant
/// settings.
pub struct ImplicitIsland {
    solver: Solver,
    map: Map,
    coupled: Coupled<f64>,
    driver: Driver,
    loops: Vec<usize>,
    shapes: Vec<(Shape, Material)>,
    counts: (usize, usize, usize, usize),
    moving: [usize; 2],
    steps: u64,
    /// Its step now, s, and its clock's tick, which it takes but where it is at ease (`tiers`).
    dt: f64,
    tick: f64,
    eased: Option<tiers::Eased>,
    /// How many of its steps make one of its controls' ([`Scene::make_finer`]).
    finer: u64,
    loop_gap: f64,
    lines: Vec<Line>,
    /// Whether a part of it has no finite place or speed any more: it stands still from then on, and is a fault.
    lost: bool,
}

impl ImplicitIsland {
    /// Builds a scale-`k` crane at `origin` in collision group `group` from `seed` on `kn-implicit` + `linear` +
    /// `secant`. Pass `shares = 1` for single-thread per island (optimal for 1 crane and parallel fleets) or `0` to
    /// split a large elimination tree across the pool.
    #[must_use]
    pub fn build(origin: DVec3, k: u32, group: u32, seed: u64, shares: usize) -> Option<Self> {
        let mut world = coupled_world();
        let net = NetSettings { linear: true, secant: true, ..NetSettings::default() };
        let (machine, coupled) = Machine::build_with(&mut world, (origin, k, group, seed), net)?;
        let (hook, base) = machine.watch();
        let counts = machine.counts;
        Some(Self::from_world(
            &world,
            coupled,
            Driver::Crane { machine, watch: (hook.index(), base.index()) },
            counts,
            shares,
        ))
    }

    /// Builds a scale-`k` hydraulic rig (`Rig240`) at `origin` from `seed` on `kn-implicit` + `linear` + `secant`.
    #[must_use]
    pub fn build_hydraulics(origin: DVec3, k: u32, seed: u64, shares: usize) -> Option<Self> {
        let mut stage = Stage::new(coupled_world());
        let net = NetSettings { linear: true, secant: true, ..NetSettings::default() };
        let rig = hydraulics::build_with(&mut stage, origin, k, seed, net)?;
        let counts = rig.rig_counts();
        let coupled = stage.nets.pop()?;
        Some(Self::from_world(&stage.world, coupled, Driver::Hydraulics(rig), counts, shares))
    }

    /// Builds pickup rig `r` of scale `k` on `kn-implicit` (with P4.3 moving-body contacts, P5 cargo merging, and
    /// exact radial DC harness).
    #[must_use]
    pub fn build_pickup(r: u32, k: u32, seed: u64, spacing: f64) -> Option<Self> {
        Self::build_pickup_with(r, (k, seed, spacing), NetSettings::default())
    }

    /// As [`ImplicitIsland::build_pickup`], its harness solved with `net` (a gate's comparison, `gate::pickup`).
    #[must_use]
    pub fn build_pickup_with(r: u32, (k, seed, spacing): (u32, u64, f64), net: NetSettings) -> Option<Self> {
        let mut stage = Stage::new(coupled_world());
        let one = PickupOne::add_with(&mut stage, (r, k, seed, spacing), net)?;
        let counts = one.rig_counts();
        let coupled = stage.nets.pop()?;
        Some(Self::from_world(&stage.world, coupled, Driver::Pickup(one), counts, 1))
    }

    /// Builds scene I's road train of scale `k` at `origin` on `kn-implicit` (P4.4 dynamic mass, body addition, and
    /// reaction-load recovery for welded-group stress screening).
    #[must_use]
    pub fn build_train(k: u32, origin: DVec3, shares: usize) -> Option<Self> {
        let size = (usize::try_from(k.max(1)).ok()?, WAGONS);
        Self::lay_train(size, origin, shares, true)
    }

    /// [`ImplicitIsland::build_train`] of so many rows of so many wagons, with its welds' frames if `framed`.
    pub(crate) fn lay_train(size: (usize, usize), origin: DVec3, shares: usize, framed: bool) -> Option<Self> {
        let mut stage = Stage::new(coupled_world());
        let train = Train::lay_down(&mut stage, size, origin, framed)?;
        let counts = train.counts();
        let coupled = Coupled::new(kn_net::Network::default());
        let mut imp = Self::from_world(&stage.world, coupled, Driver::Train(Box::new(train)), counts, shares);
        imp.solver.set_track_reactions(true);
        // Laid touching the ground, the train is settled on it before its first step, so the scene starts at rest,
        // not dropped onto its wheels (`damage-wear-structure.md` §7.2 (3), #59).
        imp.solver.settle(Solver::SETTLE_STEPS, Solver::STILL);
        Some(imp)
    }

    fn from_world(
        world: &kn_physics::World,
        coupled: Coupled<f64>,
        driver: Driver,
        counts: (usize, usize, usize, usize),
        shares: usize,
    ) -> Self {
        let (parts, real) = world.moving_parts();
        let shapes: Vec<(Shape, Material)> =
            world.bodies().filter_map(|b| Some((world.shape(b)?, world.material(b)?))).collect();
        let export = world.export();
        let (m, map) = model::model(&export);
        let loops: Vec<usize> = export
            .joints
            .iter()
            .filter(|(_, j)| j.position.is_none() && !matches!(j.desc.kind, JointKind::Fixed))
            .filter_map(|(id, _)| map.get(id.index()).copied().flatten().map(|(idx, _)| idx))
            .collect();
        let settings = Settings { shares, ..Settings::default() };
        let dt = settings.step;
        let solver = Solver::new(&m, settings);
        Self {
            solver,
            map,
            coupled,
            driver,
            loops,
            shapes,
            counts,
            moving: [parts, real],
            steps: 0,
            dt,
            tick: dt,
            eased: None,
            finer: 1,
            loop_gap: 0.0,
            lines: Vec::new(),
            lost: false,
        }
    }

    /// One world step on its own, apart from its scene: for tracing one island (`examples/islandnet.rs`).
    pub fn step_once(&mut self) -> Split {
        self.step()
    }

    /// Its network and its ports.
    #[must_use]
    pub const fn coupled(&self) -> &Coupled<f64> {
        &self.coupled
    }

    fn step(&mut self) -> Split {
        // One crane of F's twenty-one flew apart and went on for hours at forty times a whole one's cost, and no run said so.
        if self.lost {
            return Split::default();
        }
        let split = if self.steps.is_multiple_of(self.finer) || matches!(self.driver, Driver::Train(_)) {
            self.go(time_of(self.steps, self.tick), self.steps)
        } else {
            self.carry_on()
        };
        self.steps += 1;
        self.lost = !self.solver.whole();
        split
    }

    /// One step at scene time `t` (s), numbered `step`.
    fn go(&mut self, t: f64, step: u64) -> Split {
        if let Driver::Train(train) = &mut self.driver {
            let t_ctl = Instant::now();
            let event = train.control_implicit(&mut self.solver, &mut self.shapes, t, step);
            let control = t_ctl.elapsed().as_secs_f64() * 1e3;
            let t_phys = Instant::now();
            self.solver.step();
            let physics = t_phys.elapsed().as_secs_f64() * 1e3;
            return Split { physics, networks: 0.0, coupling: 0.0, control, event };
        }
        let t_ctl = Instant::now();
        let event = match &mut self.driver {
            Driver::Crane { machine, .. } => {
                machine.control(&mut self.coupled.net, t);
                false
            }
            Driver::Hydraulics(rig) => {
                rig.drive_net(&mut self.coupled.net, t);
                false
            }
            Driver::Pickup(one) => one.drive_net(&mut self.coupled.net, t),
            Driver::Train(_) | Driver::Given => false,
        };
        let control = t_ctl.elapsed().as_secs_f64() * 1e3;
        Split { control, event, ..self.carry_on() }
    }

    /// One step of its bodies and its network, its controls as they stand.
    pub(crate) fn carry_on(&mut self) -> Split {
        let t_cpl1 = Instant::now();
        self.coupled.sense(&View { solver: &self.solver, map: &self.map });
        let cpl1 = t_cpl1.elapsed().as_secs_f64() * 1e3;

        let t_net1 = Instant::now();
        self.coupled.solve(self.dt);
        let net1 = t_net1.elapsed().as_secs_f64() * 1e3;

        let t_cpl2 = Instant::now();
        self.lines.clear();
        self.coupled.drive(&mut self.lines);
        for l in &self.lines {
            if let Some((k, _)) = self.map.get(l.joint.index()).copied().flatten() {
                self.solver.set_drive(k, l.effort, l.damping);
            }
        }
        let cpl2 = t_cpl2.elapsed().as_secs_f64() * 1e3;

        let t_phys = Instant::now();
        self.solver.step();
        let physics = t_phys.elapsed().as_secs_f64() * 1e3;

        let t_cpl3 = Instant::now();
        self.coupled.settle(&View { solver: &self.solver, map: &self.map }, self.dt);
        let cpl3 = t_cpl3.elapsed().as_secs_f64() * 1e3;

        let t_net2 = Instant::now();
        self.coupled.commit();
        let net2 = t_net2.elapsed().as_secs_f64() * 1e3;

        let gap = self.loops.iter().map(|&k| self.solver.joint_gap(k)).fold(0.0, kn_math::det::max);
        self.loop_gap = kn_math::det::max(self.loop_gap, gap);

        Split { physics, networks: net1 + net2, coupling: cpl1 + cpl2 + cpl3, ..Split::default() }
    }

    fn status(&self) -> String {
        match &self.driver {
            Driver::Crane { watch: (hook, base), .. } => {
                let (hp, _) = self.solver.body_pose(*hook);
                let (_, bq) = self.solver.body_pose(*base);
                let along = bq * DVec3::X;
                let boom = libm::atan2(along.y, kn_math::det::sqrt(along.x * along.x + along.z * along.z)).to_degrees();
                format!("hook at {:.3} m, boom at {boom:.2}°", hp.y)
            }
            Driver::Hydraulics(_) | Driver::Pickup(_) | Driver::Given => String::new(),
            Driver::Train(train) => train.status_str(),
        }
    }

    /// A hash of its bodies' poses and velocities alone, its network left out (a gate's comparison, `gate::pickup`).
    #[must_use]
    pub fn bodies_hash(&self) -> u64 {
        let mut h = Hasher::default();
        self.hash_bodies(&mut h);
        h.finish()
    }

    pub(crate) fn hash_into(&self, h: &mut Hasher) {
        self.hash_bodies(h);
        h.network(&self.coupled.net);
    }

    fn hash_bodies(&self, h: &mut Hasher) {
        for i in 0..self.shapes.len() {
            let (x, q) = self.solver.body_pose(i);
            let (v, w) = self.solver.body_velocity(i);
            h.vec(x);
            h.f64(q.x);
            h.f64(q.y);
            h.f64(q.z);
            h.f64(q.w);
            h.vec(v);
            h.vec(w);
        }
    }
}

/// An island inside a parallel scene: either a `kn-implicit` crane or a standard `kn-physics` stage.
pub enum FleetIsland {
    /// An articulated machine stepped by `kn-implicit` + P2 networks.
    Implicit(Box<ImplicitIsland>),
    /// A standard `Stage` island (used for networks/hydraulics in `F-everything`).
    Stage(Box<Island>),
}

impl FleetIsland {
    fn step(&mut self) -> Split {
        match self {
            Self::Implicit(i) => i.tick_on(),
            Self::Stage(i) => i.step(),
        }
    }
}

/// A scene of independent islands (implicit cranes and/or standard stages) stepped in parallel over whole frames.
pub struct ImplicitScene {
    islands: Vec<FleetIsland>,
    steps_per_frame: u32,
    /// What a step of each island cost the last time (ms).
    costs: Vec<f64>,
}

impl ImplicitScene {
    /// Wraps `islands`, stepping `steps_per_frame` world steps per 60 fps frame.
    #[must_use]
    pub fn new(mut islands: Vec<FleetIsland>, steps_per_frame: u32) -> Self {
        // When many islands already saturate all CPU cores in parallel, disable nested Rayon fan-out inside each
        // island's small network.
        if islands.len() >= 8 {
            for isl in &mut islands {
                if let FleetIsland::Implicit(imp) = isl {
                    imp.coupled.net.set_parallel(false);
                }
            }
        }
        let mut scene = Self { islands, steps_per_frame, costs: Vec::new() };
        scene.set_eased(true);
        scene
    }

    /// Enables or disables P5 cargo merging on every island.
    pub fn set_cargo(&mut self, enabled: bool) {
        for isl in &mut self.islands {
            match isl {
                FleetIsland::Implicit(imp) => imp.solver.set_cargo(enabled),
                FleetIsland::Stage(s) => s.stage.world.set_cargo(enabled.then(kn_physics::Cargo::default)),
            }
        }
    }

    /// Has every machine stepped as finely as its motion asks, as it is made (decision §1670), or on every tick.
    pub fn set_eased(&mut self, eased: bool) {
        for isl in &mut self.islands {
            if let FleetIsland::Implicit(imp) = isl {
                imp.set_eased(eased);
            }
        }
    }

    /// Total P5 cargo-merging counts `(currently merged, total merges, total splits)` across all islands.
    #[must_use]
    pub fn cargo_counts(&self) -> (usize, u64, u64) {
        let (mut m, mut ms, mut sp) = (0, 0, 0);
        for isl in &self.islands {
            match isl {
                FleetIsland::Implicit(imp) => {
                    let (a, b, c) = imp.solver.cargo_counts();
                    m += a;
                    ms += b;
                    sp += c;
                }
                FleetIsland::Stage(s) => {
                    let c = s.stage.world.cargo_counts();
                    m += c.merged;
                    ms += c.merges;
                    sp += c.splits;
                }
            }
        }
        (m, ms, sp)
    }

    /// Number of islands in this scene.
    #[must_use]
    pub fn island_count(&self) -> usize {
        self.islands.len()
    }

    /// A frame's steps: the one island's in turn, or every island's side by side.
    fn frame(&mut self) -> (f64, Split) {
        let per = self.steps_per_frame.max(1);
        if self.islands.len() == 1 {
            let mut sum = Split::default();
            for _ in 0..per {
                let s = self.islands.first_mut().map_or_else(Split::default, FleetIsland::step);
                sum.physics += s.physics;
                sum.networks += s.networks;
                sum.coupling += s.coupling;
                sum.control += s.control;
                sum.event |= s.event;
            }
            (sum.total(), sum)
        } else {
            self.run_parallel(per)
        }
    }

    /// Every island's `steps` steps side by side. A free thread takes the island with the most work left, by what its
    /// steps cost the last time, and steps it to its end, its state warm in that core's cache from one step to the
    /// next. Once fewer islands wait than there are threads, a thread asks again after each step for the one with the
    /// most left, so that the frame's last work ends together. The longest first is Graham's rule ("Bounds on
    /// multiprocessing timing anomalies", SIAM J. Appl. Math. 17(2), 1969), and Hu's where the pieces are chains
    /// ("Parallel sequencing and assembly line problems", Operations Research 9(6), 1961). Each island's steps run in
    /// their order and touch only that island, so the results are the same bit for bit whichever thread runs them.
    fn run_parallel(&mut self, steps: u32) -> (f64, Split) {
        let start = Instant::now();
        let mut accs = vec![Split::default(); self.islands.len()];
        self.costs.resize(self.islands.len(), 0.0);
        let ready = self.islands.iter_mut().zip(accs.iter_mut()).zip(&self.costs);
        let ready = Mutex::new(ready.map(|((isl, acc), &cost)| Ready { isl, acc, cost, left: steps }).collect());
        rayon::scope(|scope| {
            for _ in 1..rayon::current_num_threads() {
                scope.spawn(|_| work(&ready));
            }
            work(&ready);
        });
        for (cost, acc) in self.costs.iter_mut().zip(&accs) {
            *cost = acc.total() / f64::from(steps.max(1));
        }
        let sum = accs.iter().fold(Split::default(), |mut a, b| {
            a.add(b);
            a
        });
        let wall = start.elapsed().as_secs_f64() * 1e3;
        let total = sum.total();
        let split = if total > 0.0 {
            let scale = wall / total;
            Split {
                physics: sum.physics * scale,
                networks: sum.networks * scale,
                coupling: sum.coupling * scale,
                control: sum.control * scale,
                event: sum.event,
            }
        } else {
            Split { physics: wall, event: sum.event, ..Split::default() }
        };
        (wall, split)
    }
}

/// An island no thread is stepping, with the steps it has left and what one cost the last time (ms).
struct Ready<'a> {
    isl: &'a mut FleetIsland,
    acc: &'a mut Split,
    cost: f64,
    left: u32,
}

/// Steps the ready islands, the most work left first, until none is ready ([`ImplicitScene::run_parallel`]). An island
/// another thread is stepping is that thread's to take again.
fn work(ready: &Mutex<Vec<Ready<'_>>>) {
    let list = || ready.lock().unwrap_or_else(PoisonError::into_inner);
    let mut held = longest(&mut list());
    while let Some(mut r) = held {
        if r.left > 0 {
            r.acc.add(&r.isl.step());
            r.left -= 1;
        }
        let mut list = list();
        held = if r.left == 0 {
            longest(&mut list)
        } else if list.len() >= rayon::current_num_threads() {
            Some(r)
        } else {
            list.push(r);
            longest(&mut list)
        };
    }
}

/// Takes the ready island with the most work left out of `list`.
fn longest<'a>(list: &mut Vec<Ready<'a>>) -> Option<Ready<'a>> {
    let work = |r: &Ready<'_>| r.cost * f64::from(r.left);
    let most = list.iter().enumerate().max_by(|(_, a), (_, b)| work(a).total_cmp(&work(b))).map(|(i, _)| i)?;
    Some(list.swap_remove(most))
}

impl Scene for ImplicitScene {
    /// On the global pool's threads whatever pool the calling thread is in (`kn_physics::wide`): a small world stepped
    /// on the calling thread leaves it the one thread of a pool of its own, and the islands' loop then ran on it alone,
    /// one machine after another (decisions §57).
    fn step(&mut self) -> Split {
        kn_physics::wide(|| {
            if self.islands.len() == 1 {
                self.islands.first_mut().map_or_else(Split::default, FleetIsland::step)
            } else {
                self.run_parallel(1).1
            }
        })
    }

    fn step_frame(&mut self) -> (f64, Split) {
        kn_physics::wide(|| self.frame())
    }

    fn is_parallel_frame(&self) -> bool {
        self.islands.len() > 1
    }

    fn stages(&self) -> Vec<&Stage> {
        self.islands
            .iter()
            .filter_map(|isl| match isl {
                FleetIsland::Stage(s) => Some(&s.stage),
                FleetIsland::Implicit(_) => None,
            })
            .collect()
    }

    fn save(&self) -> Result<Vec<Vec<u8>>, String> {
        self.save_islands()
    }

    fn load(&mut self, saves: &[Vec<u8>]) -> Result<(), String> {
        self.load_islands(saves)
    }

    fn stages_mut(&mut self) -> Vec<&mut Stage> {
        self.islands
            .iter_mut()
            .filter_map(|isl| match isl {
                FleetIsland::Stage(s) => Some(&mut s.stage),
                FleetIsland::Implicit(_) => None,
            })
            .collect()
    }

    /// On every tick from here on.
    fn make_finer(&mut self, times: u32) {
        self.set_eased(false);
        for isl in &mut self.islands {
            match isl {
                FleetIsland::Implicit(imp) => {
                    imp.set_step(imp.tick / f64::from(times.max(1)));
                    imp.finer *= u64::from(times.max(1));
                }
                FleetIsland::Stage(s) => s.stage.make_finer(times),
            }
        }
    }

    fn readings(&self) -> Readings {
        let mut out = Readings::default();
        for isl in &self.islands {
            match isl {
                FleetIsland::Implicit(imp) => imp.read(&mut out),
                FleetIsland::Stage(s) => out.stage(&s.stage),
            }
        }
        out
    }

    fn info(&self) -> Info {
        let mut info = Info { steps_per_frame: self.steps_per_frame, ..Info::default() };
        for isl in &self.islands {
            match isl {
                FleetIsland::Implicit(imp) => {
                    let (b, j, l, c) = imp.counts;
                    info.bodies += b;
                    info.joints += j;
                    info.loops += l;
                    info.couplings += c;
                    info.moving[0] += imp.moving[0];
                    info.moving[1] += imp.moving[1];
                    let nodes = imp.coupled.net.node_count();
                    let elements = imp.coupled.net.element_count();
                    info.nodes += nodes;
                    info.elements += elements;
                    if nodes > 0 || elements > 0 {
                        info.networks += 1;
                    }
                }
                FleetIsland::Stage(s) => {
                    for p in &s.parts {
                        let (b, j, l, c) = p.counts();
                        info.bodies += b;
                        info.joints += j;
                        info.loops += l;
                        info.couplings += c;
                    }
                    let (n, e) = s.stage.network_size();
                    info.nodes += n;
                    info.elements += e;
                    info.networks += s.stage.nets.len() + s.stage.ac.len();
                    let (parts, real) = s.stage.world.moving_parts();
                    info.moving[0] += parts;
                    info.moving[1] += real;
                }
            }
        }
        info
    }

    fn metrics(&self) -> Metrics {
        let mut m = Metrics::default();
        for isl in &self.islands {
            match isl {
                FleetIsland::Implicit(imp) => {
                    m.network_size[0] += imp.coupled.net.node_count();
                    m.network_size[1] += imp.coupled.net.element_count();
                    m.faults[0] += u64::from(imp.lost);
                    m.faults[1] += u64::from(imp.coupled.failures);
                    m.faults[2] += u64::from(imp.coupled.unconverged);
                    m.faults[3] += imp.solver.stats().unsettled;
                    m.loop_gap = kn_math::det::max(m.loop_gap, imp.loop_gap);
                    m.folds[0] += u64::from(imp.coupled.short_stepped);
                    m.folds[1] += u64::from(imp.coupled.singular);
                }
                FleetIsland::Stage(s) => {
                    let st = &s.stage;
                    let (n, e) = st.network_size();
                    m.network_size[0] += n;
                    m.network_size[1] += e;
                    let (f, u) = st.solve_faults();
                    m.faults[0] += st.world.faults();
                    m.faults[1] += u64::from(f);
                    m.faults[2] += u64::from(u);
                    m.faults[3] += st.world.unsettled();
                    let gap = st.world.worst_loop_gap().map_or(0.0, |(_, g)| g.value());
                    m.loop_gap = kn_math::det::max(m.loop_gap, gap);
                    let (sh, sg) = st.short_steps();
                    m.folds[0] += u64::from(sh);
                    m.folds[1] += u64::from(sg);
                    m.folds[2] += st.world.refused();
                }
            }
        }
        m
    }

    fn visuals(&self) -> Vec<(usize, usize, Shape, Material, Pose)> {
        let mut out = Vec::new();
        for (island, isl) in self.islands.iter().enumerate() {
            match isl {
                FleetIsland::Implicit(imp) => {
                    for (idx, &(shape, material)) in imp.shapes.iter().enumerate() {
                        if island > 0 && shape.volume().value() >= 1e6 {
                            continue;
                        }
                        let (position, rotation) = imp.solver.body_pose(idx);
                        out.push((island, idx, shape, material, Pose { position, rotation }));
                    }
                }
                FleetIsland::Stage(s) => {
                    let w = &s.stage.world;
                    for (idx, b) in w.bodies().enumerate() {
                        if let (Some(shape), Some(material), Some(pose)) = (w.shape(b), w.material(b), w.pose(b)) {
                            if island > 0 && shape.volume().value() >= 1e6 {
                                continue;
                            }
                            out.push((island, idx, shape, material, pose));
                        }
                    }
                }
            }
        }
        out
    }

    fn ropes(&self) -> Vec<Vec<kn_math::DVec3>> {
        let each = |island: &FleetIsland| match island {
            FleetIsland::Implicit(imp) => imp.solver.rope_curves(),
            FleetIsland::Stage(s) => s.stage.world.ropes().map(|r| s.stage.world.rope_curve(r)).collect(),
        };
        self.islands.iter().flat_map(each).collect()
    }

    fn body_pose(&self, island: usize, body: usize) -> Option<Pose> {
        match self.islands.get(island)? {
            FleetIsland::Implicit(imp) => {
                if body >= imp.shapes.len() {
                    return None;
                }
                let (position, rotation) = imp.solver.body_pose(body);
                Some(Pose { position, rotation })
            }
            FleetIsland::Stage(s) => {
                let id = s.stage.world.bodies().nth(body)?;
                s.stage.world.pose(id)
            }
        }
    }

    fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        for isl in &self.islands {
            match isl {
                FleetIsland::Implicit(imp) => imp.hash_into(&mut h),
                FleetIsland::Stage(s) => s.stage.hash_into(&mut h),
            }
        }
        h.finish()
    }

    fn status(&self) -> String {
        let mut parts = Vec::new();
        let (mut fails, mut unconverged) = (0_u32, 0_u32);
        for isl in &self.islands {
            match isl {
                FleetIsland::Implicit(imp) => {
                    let s = imp.status();
                    if !s.is_empty() {
                        parts.push(s);
                    }
                    fails += imp.coupled.failures;
                    unconverged += imp.coupled.unconverged;
                }
                FleetIsland::Stage(s) => {
                    for p in &s.parts {
                        let text = p.status(&s.stage);
                        if !text.is_empty() {
                            parts.push(text);
                        }
                    }
                    let (f, u) = s.stage.solve_faults();
                    fails += f;
                    unconverged += u;
                }
            }
        }
        let mut out = crate::scene::told(&parts);
        if fails + unconverged > 0 {
            out.push_str(&format!(" [solves failed {fails}, unconverged {unconverged}]"));
        }
        out
    }
}

/// Scene A / A-monster: one articulated machine of scale `k` on `kn-implicit` + P2 linear/secant networks.
#[must_use]
pub fn single(k: u32, seed: u64) -> ImplicitScene {
    // One crane is fastest single-threaded (192 µs/step on M4); larger monster cranes split their factor on the pool.
    let shares = usize::from(k <= 1);
    let islands: Vec<FleetIsland> = ImplicitIsland::build(DVec3::ZERO, k, 1, seed, shares)
        .into_iter()
        .map(|i| FleetIsland::Implicit(Box::new(i)))
        .collect();
    ImplicitScene::new(islands, 4)
}

/// Scene B (pickups): `100 k` loaded pickups stepped in parallel on `kn-implicit` + P5 cargo merging.
#[must_use]
pub fn pickups(k: u32, seed: u64) -> ImplicitScene {
    crate::scenes::pickups::scene(k, seed)
}

#[cfg(test)]
mod tests;
