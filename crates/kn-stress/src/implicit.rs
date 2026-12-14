//! The implicit machine step's spike (physics plan P3) on scene A: the same crane and its real hydraulic network,
//! stepped once by the world (`kn-physics`, the shipping path, untouched) and once by `kn-implicit`, each step's
//! physics timed and the hook, the boom and the joints' gaps sampled, so the two can be set side by side from one run on
//! one machine (`examples/implicit.rs`). The world stays the default; this is the switch.

mod model;
pub mod scene;

use std::time::Instant;

use kn_couple::Line;
use kn_math::DVec3;
use kn_physics::World;

use crate::scenes::machine::{Machine, coupled_world_with};
use crate::stage::Stage;
use crate::{Coupled, time_of};

pub use kn_implicit::Settings;
/// The networks' settings (P2: `linear` steps them linearly implicit).
pub use kn_net::Settings as NetSettings;

/// One run's figures.
#[derive(Clone, Debug, Default)]
pub struct Report {
    /// Steps run.
    pub steps: u64,
    /// One step's physics, average and worst, ms.
    pub physics_ms: [f64; 2],
    /// One step's networks and ports, average, ms.
    pub networks_ms: f64,
    /// The widest loop joint's gap over the run, m (for the spike, its joints that are loops in the world).
    pub loop_gap: f64,
    /// The widest gap of any joint over the run, m.
    pub any_gap: f64,
    /// Failed and unconverged network solves, and the world's faults.
    pub faults: [u64; 3],
    /// Every second: time, hook height and boom angle (degrees).
    pub samples: Vec<[f64; 3]>,
    /// An FNV-1a hash of every body's final pose and velocity bits (the same run must give the same).
    pub hash: u64,
    /// Anything else to say.
    pub note: String,
}

/// The boom's angle above the horizontal, degrees, from its base section's rotation.
fn boom_angle(rotation: kn_math::DQuat) -> f64 {
    let along = rotation * DVec3::X;
    libm::atan2(along.y, kn_math::det::sqrt(along.x * along.x + along.z * along.z)).to_degrees()
}

fn ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1e3
}

/// An FNV-1a hash of the first `n` bodies' poses and velocities.
fn hash(solver: &kn_implicit::Solver, n: usize) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for i in 0..n {
        let (x, q) = solver.body_pose(i);
        let (v, w) = solver.body_velocity(i);
        for f in [x.x, x.y, x.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z] {
            for b in f.to_bits().to_le_bytes() {
                h = (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
            }
        }
    }
    h
}

/// An FNV-1a hash of every world body's pose and velocity, as `hash` gives the spike's.
fn world_hash(world: &World) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in world.bodies() {
        let (Some(p), Some((v, w))) = (world.pose(b), world.velocity(b)) else { continue };
        let (x, q) = (p.position, p.rotation);
        for f in [x.x, x.y, x.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z] {
            for b in f.to_bits().to_le_bytes() {
                h = (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
            }
        }
    }
    h
}

/// Scene A at scale 1 from `seed` in a world of `substeps` substeps a step: its world, machine and network.
fn build(seed: u64, substeps: usize, net: NetSettings) -> Option<(World, Machine, Coupled<f64>)> {
    let mut world = coupled_world_with(substeps);
    let (machine, coupled) = Machine::build_with(&mut world, (DVec3::ZERO, 1, 1, seed), net)?;
    Some((world, machine, coupled))
}

/// The average of `xs`.
fn mean(sum: f64, n: u64) -> f64 {
    sum / f64::from(u32::try_from(n.max(1)).unwrap_or(u32::MAX))
}

/// Scene A stepped `steps` times by the world, as the stress bench steps it with `substeps` 1 (more make a finer
/// reference: the network still steps at the coupled rate).
#[must_use]
pub fn stock(steps: u64, seed: u64, substeps: usize, net: NetSettings) -> Option<Report> {
    let (world, machine, coupled) = build(seed, substeps, net)?;
    let (hook, base) = machine.watch();
    let mut stage = Stage::new(world);
    stage.nets.push(coupled);
    let dt = stage.dt;
    let mut r = Report::default();
    let (mut physics, mut networks) = (0.0, 0.0);
    for step in 0..steps {
        let t = time_of(step, dt);
        if let Some(c) = stage.nets.first_mut() {
            machine.control(&mut c.net, t);
        }
        let split = stage.step();
        physics += split.physics;
        networks += split.networks + split.coupling;
        r.physics_ms[1] = r.physics_ms[1].max(split.physics);
        r.loop_gap = r.loop_gap.max(stage.world.worst_loop_gap().map_or(0.0, |(_, g)| g.value()));
        if (step + 1) % 240 == 0 {
            let h = stage.world.pose(hook).map_or(f64::NAN, |p| p.position.y);
            let b = stage.world.pose(base).map_or(f64::NAN, |p| boom_angle(p.rotation));
            r.samples.push([time_of(step + 1, dt), h, b]);
        }
    }
    r.any_gap = r.loop_gap;
    r.steps = steps;
    r.physics_ms[0] = mean(physics, steps);
    r.networks_ms = mean(networks, steps);
    let (fails, unconverged) = stage.solve_faults();
    r.faults = [u64::from(fails), u64::from(unconverged), stage.world.faults()];
    r.hash = world_hash(&stage.world);
    Some(r)
}

/// Scene A stepped `steps` times by the implicit solver with `settings`, its network coupled as the world's is.
#[must_use]
pub fn implicit(steps: u64, seed: u64, settings: Settings, net: NetSettings) -> Option<Report> {
    let (world, machine, mut coupled) = build(seed, 1, net)?;
    let (hook, base) = machine.watch();
    let export = world.export();
    let loops: Vec<usize> = export
        .joints
        .iter()
        .filter(|(_, j)| j.position.is_none() && !matches!(j.desc.kind, kn_physics::JointKind::Fixed))
        .map(|(id, _)| id.index())
        .collect();
    let (m, map) = model::model(&export);
    let built = Instant::now();
    let mut solver = kn_implicit::Solver::new(&m, settings);
    let build_ms = ms(built);
    let dt = settings.step;
    let mut lines: Vec<Line> = Vec::new();
    let mut r = Report::default();
    let (mut physics, mut networks, mut iterations) = (0.0, 0.0, 0.0);
    for step in 0..steps {
        let t = time_of(step, dt);
        machine.control(&mut coupled.net, t);
        let t0 = Instant::now();
        coupled.sense(&model::View { solver: &solver, map: &map });
        coupled.solve(dt);
        iterations += f64::from(coupled.net.report().iterations);
        lines.clear();
        coupled.drive(&mut lines);
        for l in &lines {
            if let Some((k, _)) = map.get(l.joint.index()).copied().flatten() {
                solver.set_drive(k, l.effort, l.damping);
            }
        }
        let net_a = ms(t0);
        let t1 = Instant::now();
        solver.step();
        let p = ms(t1);
        let t2 = Instant::now();
        coupled.settle(&model::View { solver: &solver, map: &map }, dt);
        coupled.commit();
        iterations += f64::from(coupled.net.report().iterations);
        networks += net_a + ms(t2);
        physics += p;
        r.physics_ms[1] = r.physics_ms[1].max(p);
        let gap = loops.iter().filter_map(|&j| map.get(j).copied().flatten()).map(|(k, _)| solver.joint_gap(k));
        r.loop_gap = r.loop_gap.max(gap.fold(0.0, f64::max));
        r.any_gap = r.any_gap.max(solver.widest_gap());
        if (step + 1) % 240 == 0 {
            let (hp, _) = solver.body_pose(hook.index());
            let (_, bq) = solver.body_pose(base.index());
            r.samples.push([time_of(step + 1, dt), hp.y, boom_angle(bq)]);
        }
    }
    r.hash = hash(&solver, export.bodies.len());
    r.steps = steps;
    r.physics_ms[0] = mean(physics, steps);
    r.networks_ms = mean(networks, steps);
    r.faults = [u64::from(coupled.failures), u64::from(coupled.unconverged), 0];
    let s = solver.stats();
    let (unknowns, blocks) = solver.size();
    r.note = format!(
        "built in {build_ms:.1} ms; {unknowns} unknowns, {blocks} blocks in the factor; {:.2} factorisations a step ({:.2} partial, {:.1} columns each); \
         assemble {:.3}, factor+solve {:.3}, rest {:.3} ms a step; pivots raised {}; network iterations {:.1} a step",
        mean(f64::from(u32::try_from(s.factorisations).unwrap_or(u32::MAX)), s.steps),
        mean(f64::from(u32::try_from(s.partial).unwrap_or(u32::MAX)), s.steps),
        mean(f64::from(u32::try_from(s.redone).unwrap_or(u32::MAX)), s.partial),
        mean(s.assemble * 1e3, s.steps),
        mean(s.factor * 1e3, s.steps),
        mean(s.rest * 1e3, s.steps),
        s.raised,
        mean(iterations, steps)
    );
    Some(r)
}
