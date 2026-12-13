//! Physics plan P1 on scene B (the fleet): its machines stepped as whole-frame island tasks ([`crate::archipelago`]).
//! Each machine starts with a world and network of its own and runs all of a frame's steps in one task on the pool,
//! so no step waits on the others at a world-wide barrier; machines that may meet are joined first. Beside it the
//! same machines stepped as today's fleet, one world and every network on one stage; and a hash of each machine's
//! bodies and network, so the two can be compared bit for bit.

use std::time::Instant;

use kn_math::DVec3;

use crate::Part;
use crate::archipelago::{Archipelago, Island};
use crate::hash::Hasher;
use crate::scenes::machine::{Worked, coupled_world};
use crate::stage::Stage;

/// Steps in a 60 fps frame at 240 Hz.
const STEPS_PER_FRAME: u32 = 4;
/// The fleet's spacing, m (`scenes::fleet`).
pub const SPACING: f64 = 30.0;

/// One run's figures.
#[derive(Clone, Debug, Default)]
pub struct Report {
    /// A frame's wall time, average and worst, ms.
    pub frame_ms: [f64; 2],
    /// Each machine's hash at the end: its bodies' poses and velocities and its network's state.
    pub machines: Vec<u64>,
    /// The bodies (but the ground) and every network of the first stage, hashed: for the islands, the first island's;
    /// for today's, the one stage's.
    pub whole: u64,
    /// World faults and failed or unconverged network solves, over every machine.
    pub faults: u64,
    /// For the islands: the islands at the end, joins made before a frame, late and refused, and the frame before which
    /// the last join was made.
    pub islands: [u32; 5],
}

/// Machine `m`'s origin, in rows of five `spacing` apart (`scenes::fleet`).
fn origin(m: u32, spacing: f64) -> DVec3 {
    DVec3::new(f64::from(m % 5) * spacing, 0.0, f64::from(m / 5) * spacing)
}

/// The bodies `range` of `world` and networks `nets`, hashed.
fn hash(stage: &Stage, range: core::ops::Range<usize>, nets: core::ops::Range<usize>) -> u64 {
    let mut h = Hasher::default();
    let w = &stage.world;
    for b in w.bodies().skip(range.start).take(range.len()) {
        if let Some(p) = w.pose(b) {
            h.vec(p.position);
            h.f64(p.rotation.x);
            h.f64(p.rotation.y);
            h.f64(p.rotation.z);
            h.f64(p.rotation.w);
        }
        if let Some((v, a)) = w.velocity(b) {
            h.vec(v);
            h.vec(a);
        }
    }
    for c in stage.nets.get(nets).unwrap_or(&[]) {
        h.network(&c.net);
    }
    h.finish()
}

fn faults(stage: &Stage) -> u64 {
    let (fails, unconverged) = stage.solve_faults();
    u64::from(fails) + u64::from(unconverged) + stage.world.faults()
}

/// `n` machines `spacing` apart from `seed` (machine `m` from `seed + m`, in collision group `1 + m`, as scene B
/// builds them), each starting on its own stage as an island, stepped `frames` frames, each island's frame one task.
#[must_use]
pub fn apart(n: u32, frames: u32, seed: u64, spacing: f64) -> Report {
    let islands: Vec<Island> = (0..n)
        .filter_map(|m| {
            let mut stage = Stage::new(coupled_world());
            let part = Worked::add(&mut stage, origin(m, spacing), 1, 1 + m, seed.wrapping_add(u64::from(m)))?;
            Some(Island::new(stage, vec![part]))
        })
        .collect();
    let mut a = Archipelago::new(islands);
    let mut r = Report::default();
    let mut total = 0.0;
    for _ in 0..frames {
        let ms = a.frame(STEPS_PER_FRAME);
        total += ms;
        r.frame_ms[1] = r.frame_ms[1].max(ms);
    }
    r.frame_ms[0] = total / f64::from(frames.max(1));
    for i in &a.islands {
        // The ground is the world's first body.
        let bodies = i.stage.world.bodies().count();
        r.machines.push(hash(&i.stage, 1..bodies, 0..i.stage.nets.len()));
        r.faults += faults(&i.stage);
    }
    r.whole = r.machines.first().copied().unwrap_or(0);
    let count = u32::try_from(a.islands.len()).unwrap_or(u32::MAX);
    r.islands = [count, a.joins, a.late, a.refused, a.last_join];
    r
}

/// The same `n` machines on one stage, as scene B steps them today.
#[must_use]
pub fn together(n: u32, frames: u32, seed: u64, spacing: f64) -> Report {
    let mut stage = Stage::new(coupled_world());
    let mut parts = Vec::new();
    let mut ranges = Vec::new();
    for m in 0..n {
        let before = stage.world.bodies().count();
        if let Some(w) = Worked::add(&mut stage, origin(m, spacing), 1, 1 + m, seed.wrapping_add(u64::from(m))) {
            parts.push(w);
            ranges.push(before..stage.world.bodies().count());
        }
    }
    let mut r = Report::default();
    let (mut total, mut steps) = (0.0, 0_u64);
    for _ in 0..frames {
        let start = Instant::now();
        for _ in 0..STEPS_PER_FRAME {
            let t = crate::time_of(steps, stage.dt);
            for p in &mut parts {
                p.control(&mut stage, t, steps);
            }
            steps += 1;
            stage.step();
        }
        let ms = start.elapsed().as_secs_f64() * 1e3;
        total += ms;
        r.frame_ms[1] = r.frame_ms[1].max(ms);
    }
    r.frame_ms[0] = total / f64::from(frames.max(1));
    r.machines = ranges.into_iter().enumerate().map(|(m, range)| hash(&stage, range, m..m + 1)).collect();
    r.whole = hash(&stage, 1..stage.world.bodies().count(), 0..stage.nets.len());
    r.faults = faults(&stage);
    r
}
