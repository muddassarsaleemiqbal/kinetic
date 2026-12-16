//! Gates for a change to the networks that alters their results bit for bit (decisions §36): scene D's grid and the
//! fuzzer's random circuits, each solved with exact latency (`kn-net-core`, `network/latency.rs`) and without, side
//! by side, step by step. What each element carries is compared by its own law at each run's potentials
//! (`Network::element_flows`), so a floating common mode no element reads (a generator's unearthed star point, tied
//! to earth by its shunt alone) does not count.

mod pickup;
mod radial;

use kn_math::Complex;
use kn_net::{Network, Scalar, Settings};

use crate::composite::Part;
use crate::fuzz::circuits::{build_with, draw};
use crate::rng::Rng;
use crate::scenes::grid::Grid;
use crate::scenes::harness::Harness;
use crate::scenes::machine::coupled_world;
use crate::{Stage, time_of};

pub use pickup::{PickupGate, pickup};
pub use radial::{RadialGate, radial_circuits, radial_harness};

/// Scene D with exact latency against without, over a run.
#[derive(Clone, Debug, Default)]
pub struct GridGate {
    /// Steps run.
    pub steps: u64,
    /// Breaker openings seen, without latency and with.
    pub trips: [usize; 2],
    /// The first step whose breakers stood differently, if one did.
    pub breakers_differ: Option<u64>,
    /// The largest difference in what an element carries, A, and the step it was at.
    pub worst: (f64, u64),
    /// The largest change the run without latency made to what an element carries from one quiet step (no switching,
    /// fault or trip) to the next: its own correction of its last answer, A.
    pub correction: f64,
    /// The largest change a second solve of the same step made to what an element carries, in a third run without
    /// latency that solves every step twice before committing: the unchanged core's own correction of a step's
    /// answer, an event's step included, A.
    pub own: (f64, u64),
    /// Part-steps skipped as latent.
    pub skipped: u64,
    /// Parts the latency check found changed ([`Settings::check`]).
    pub misses: u64,
    /// The largest difference in any element's committed state (its readouts and stored numbers, each scaled by its
    /// size, at least 1), and the step it was at.
    pub states: (f64, u64),
    /// The largest difference the third run's second solve of each step made to any element's committed state, against
    /// the run without latency: the unchanged core's own correction of its readouts, scaled as `states`.
    pub own_states: (f64, u64),
}

/// Every element's flows in an AC network, in order.
type Flows = Vec<Vec<Complex>>;

/// Every element's flows in `net`, in order.
fn flows<S: Scalar>(net: &Network<S>, out: &mut Vec<Vec<S>>) {
    out.resize(net.element_count(), Vec::new());
    for (i, f) in out.iter_mut().enumerate() {
        net.element_flows(i, f);
    }
}

/// The largest difference between two sets of flows.
fn worst<S: Scalar>(a: &[Vec<S>], b: &[Vec<S>]) -> f64 {
    a.iter().zip(b).flat_map(|(x, y)| x.iter().zip(y)).map(|(&p, &q)| (p - q).magnitude()).fold(0.0, kn_math::det::max)
}

/// Every element's committed state in `net` ([`Network::element_state`]), in order.
fn states<S: Scalar>(net: &Network<S>, out: &mut Vec<String>) {
    out.resize(net.element_count(), String::new());
    for (i, s) in out.iter_mut().enumerate() {
        net.element_state(i, s);
    }
}

/// The numbers in an element's state as its `Debug` shows them, in order.
fn numbers(state: &str) -> impl Iterator<Item = f64> + '_ {
    state
        .split(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | '-' | '+' | 'e' | 'E')))
        .filter_map(|t| t.trim_start_matches(['e', 'E']).parse::<f64>().ok())
}

/// The largest difference between two runs' committed states, each number's difference scaled by its size (at least
/// 1): every readout and stored number the elements keep; infinite where their states differ in anything but numbers.
fn state_worst(a: &[String], b: &[String]) -> f64 {
    let mut worst: f64 = 0.0;
    for (x, y) in a.iter().zip(b) {
        let (p, q): (Vec<f64>, Vec<f64>) = (numbers(x).collect(), numbers(y).collect());
        let shape =
            |s: &str| s.chars().filter(|c| c.is_ascii_alphabetic() && !matches!(c, 'e' | 'E')).collect::<String>();
        if p.len() != q.len() || shape(x) != shape(y) {
            return f64::INFINITY;
        }
        for (u, v) in p.iter().zip(&q) {
            if u.to_bits() != v.to_bits() {
                worst = kn_math::det::max(
                    worst,
                    (u - v).abs() / kn_math::det::max(kn_math::det::max(u.abs(), v.abs()), 1.0),
                );
            }
        }
    }
    worst
}

/// Scene D at scale `k`, `steps` steps, solved with exact latency and without.
#[must_use]
pub fn grid(k: u32, steps: u64) -> GridGate {
    let settings = |latency| Settings { latency, check: true, ..Settings::default() };
    let mut runs: [(Stage, Grid); 2] = [false, true].map(|latency| {
        let mut stage = Stage::new(coupled_world());
        let grid = Grid::add_with(&mut stage, k, 1, settings(latency));
        (stage, grid)
    });
    let mut gate = GridGate { steps, ..GridGate::default() };
    let mut twice = Stage::new(coupled_world());
    let mut twice_grid = Grid::add_with(&mut twice, k, 1, settings(false));
    let (mut first, mut second) = (Vec::new(), Vec::new());
    let (mut off_now, mut on_now, mut was) = (Flows::new(), Flows::new(), Flows::new());
    let (mut off_states, mut on_states) = (Vec::new(), Vec::new());
    for step in 0..steps {
        let mut quiet = true;
        for (stage, grid) in &mut runs {
            quiet &= !grid.control(stage, time_of(step, stage.dt), step);
            stage.step();
        }
        let dt = twice.dt;
        twice_grid.control(&mut twice, time_of(step, dt), step);
        if let Some(c) = twice.ac.get_mut(twice_grid.net) {
            let dt = kn_units::Seconds::new(dt);
            let _ = c.net.solve(dt);
            flows(&c.net, &mut first);
            let _ = c.net.solve(dt);
            flows(&c.net, &mut second);
            c.net.commit();
            let own = worst(&first, &second);
            if own > gate.own.0 {
                gate.own = (own, step);
            }
        }
        let [(off_stage, off_grid), (on_stage, on_grid)] = &runs;
        let (Some(off), Some(on)) = (off_stage.ac.get(off_grid.net), on_stage.ac.get(on_grid.net)) else { break };
        let (off, on) = (&off.net, &on.net);
        if let Some(c) = twice.ac.get(twice_grid.net) {
            states(off, &mut off_states);
            states(&c.net, &mut on_states);
            let own = state_worst(&off_states, &on_states);
            if own > gate.own_states.0 {
                gate.own_states = (own, step);
            }
        }
        let closed = |net: &Network<Complex>, grid: &Grid| -> Vec<bool> {
            grid.breakers.iter().map(|&b| net.get(b).is_some_and(kn_net::ac::Breaker::closed)).collect()
        };
        if gate.breakers_differ.is_none() && closed(off, off_grid) != closed(on, on_grid) {
            gate.breakers_differ = Some(step);
        }
        flows(off, &mut off_now);
        flows(on, &mut on_now);
        let differ = worst(&off_now, &on_now);
        if differ > gate.worst.0 {
            gate.worst = (differ, step);
        }
        if quiet && !was.is_empty() {
            gate.correction = kn_math::det::max(gate.correction, worst(&off_now, &was));
        }
        states(off, &mut off_states);
        states(on, &mut on_states);
        let differ = state_worst(&off_states, &on_states);
        if differ > gate.states.0 {
            gate.states = (differ, step);
        }
        was.clone_from(&off_now);
        gate.skipped += u64::try_from(on.skipped_parts()).unwrap_or(0);
        gate.misses = on.latency_misses();
    }
    let [(_, off_grid), (_, on_grid)] = &runs;
    gate.trips = [off_grid.trips, on_grid.trips];
    gate
}

/// Scene C at scale `k`, `steps` steps, with exact latency and without: the first step at which a node's potential, an
/// element's flows or its committed state differ bit for bit, if one does, and the part-steps skipped. Every zone of the harness changes
/// every step (its battery discharges), so latency must skip nothing and change nothing there.
#[must_use]
pub fn harness(k: u32, steps: u64) -> (Option<u64>, u64) {
    let mut runs = [false, true].map(|latency| {
        let mut stage = Stage::new(coupled_world());
        let h = Harness::add_with(&mut stage, k, 1, Settings { latency, check: true, ..Settings::default() });
        (stage, h)
    });
    let (mut a, mut b, mut skipped) = (Vec::new(), Vec::new(), 0);
    let (mut off_states, mut on_states) = (Vec::new(), Vec::new());
    for step in 0..steps {
        for (stage, h) in &mut runs {
            h.control(stage, time_of(step, stage.dt), step);
            stage.step();
        }
        let [(off_stage, off_h), (on_stage, on_h)] = &runs;
        let (Some(off), Some(on)) = (off_stage.nets.get(off_h.net), on_stage.nets.get(on_h.net)) else { break };
        let (off, on) = (&off.net, &on.net);
        skipped += u64::try_from(on.skipped_parts()).unwrap_or(0);
        let potentials = off.nodes().all(|n| off.potential(n).to_bits() == on.potential(n).to_bits());
        flows(off, &mut a);
        flows(on, &mut b);
        let same = a.iter().flatten().zip(b.iter().flatten()).all(|(x, y)| x.to_bits() == y.to_bits());
        states(off, &mut off_states);
        states(on, &mut on_states);
        if !(potentials && same && off_states == on_states) {
            return (Some(step), skipped);
        }
    }
    (None, skipped)
}

/// Scene E with exact latency against without, the check on: its hydraulics on one tank the network keeps as a store.
#[derive(Clone, Debug, Default)]
pub struct HydraulicsGate {
    /// The largest difference in what an element carries (m³/s, A for its motor's supply), and the step it was at.
    pub worst: (f64, u64),
    /// The largest difference in any element's committed state (each number scaled by its size, at least 1), and the
    /// step it was at.
    pub states: (f64, u64),
    /// Part-steps skipped as latent.
    pub skipped: u64,
    /// Parts the latency check found changed.
    pub misses: u64,
}

/// Scene E at scale `k`, `steps` steps, with exact latency and without (the round 20 review, finding 3: no gate had
/// run hydraulics or a store with the check on).
#[must_use]
pub fn hydraulics(k: u32, steps: u64) -> HydraulicsGate {
    let mut runs = [false, true].map(|latency| {
        let mut stage = Stage::new(coupled_world());
        let settings = Settings { latency, check: true, ..Settings::default() };
        let rig = crate::scenes::hydraulics::build_with(&mut stage, kn_math::DVec3::ZERO, k, 1, settings);
        (stage, rig)
    });
    let mut gate = HydraulicsGate::default();
    let (mut a, mut b, mut x, mut y) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for step in 0..steps {
        for (stage, rig) in &mut runs {
            if let Some(rig) = rig {
                rig.control(stage, time_of(step, stage.dt), step);
            }
            stage.step();
        }
        let [(off_stage, Some(off_rig)), (on_stage, Some(on_rig))] = &runs else { break };
        let (Some(off), Some(on)) = (off_stage.nets.get(off_rig.net), on_stage.nets.get(on_rig.net)) else { break };
        let (off, on) = (&off.net, &on.net);
        flows(off, &mut a);
        flows(on, &mut b);
        let differ = worst(&a, &b);
        if differ > gate.worst.0 {
            gate.worst = (differ, step);
        }
        states(off, &mut x);
        states(on, &mut y);
        let differ = state_worst(&x, &y);
        if differ > gate.states.0 {
            gate.states = (differ, step);
        }
        gate.skipped += u64::try_from(on.skipped_parts()).unwrap_or(0);
        gate.misses = on.latency_misses();
    }
    gate
}

/// A scene stepped with the scheduled contact search (`kn-physics`, `world/active.rs`) against one with every search
/// full, side by side: the first step at which their contacts, sleep or state differ, if one does, and the searches
/// the scheduled world made on its schedule.
#[must_use]
pub fn detection(kind: crate::Kind, k: u32, steps: u64) -> (Option<u64>, u64) {
    let make = || -> Box<dyn crate::Scene> {
        match kind {
            crate::Kind::Machine => Box::new(crate::scenes::machine::single(k.max(1), 1)),
            crate::Kind::Monster => Box::new(crate::scenes::machine::single(8 * k.max(1), 1)),
            _ => crate::build(kind, k, 1),
        }
    };
    let mut scheduled = make();
    let mut full = make();
    for s in full.stages_mut() {
        s.world.set_full_detection(true);
    }
    let searches = |s: &dyn crate::Scene| s.stages().into_iter().map(|st| st.world.scheduled_searches()).sum();
    for step in 0..steps {
        scheduled.step();
        full.step();
        let differ = scheduled
            .stages()
            .into_iter()
            .zip(full.stages())
            .any(|(a, b)| a.world.detection_print() != b.world.detection_print());
        if differ || scheduled.hash() != full.hash() {
            return (Some(step), searches(scheduled.as_ref()));
        }
    }
    (None, searches(scheduled.as_ref()))
}

/// The fuzzer's random circuits with exact latency against without.
#[derive(Clone, Debug, Default)]
pub struct FuzzGate {
    /// Circuits run.
    pub circuits: u64,
    /// Circuits whose every element's flows were the same bit for bit at the end.
    pub identical: u64,
    /// The largest difference in what an element carries at the end of a run, A, and its seed.
    pub worst: (f64, u64),
    /// Seeds whose runs disagreed on failing (one failed, the other not), with what failed.
    pub disagree: Vec<(u64, String)>,
    /// Seeds that failed in both runs, with what failed.
    pub failed: Vec<(u64, String)>,
    /// Parts the latency check found changed, summed.
    pub misses: u64,
    /// The largest difference in any element's committed state at the end of a run (scaled by each number's size, at
    /// least 1), and its seed.
    pub states: (f64, u64),
}

/// `count` circuits from seed `from` on (the fuzzer's circuit seeds, `seed % 4 == 2`), `steps` steps each.
#[must_use]
pub fn circuits(from: u64, count: u64, steps: u32) -> FuzzGate {
    let mut gate = FuzzGate::default();
    let seeds = (from..).filter(|s| s % 4 == 2).take(usize::try_from(count).unwrap_or(0));
    for seed in seeds {
        let drawn = draw(&mut Rng::new(seed));
        let mut runs =
            [false, true].map(|latency| build_with(&drawn, Settings { latency, check: true, ..Settings::default() }));
        let mut fail: [Option<String>; 2] = [None, None];
        for step in 0..steps {
            for (run, f) in runs.iter_mut().zip(&mut fail) {
                if f.is_none()
                    && let Err(what) = crate::fuzz::Trial::step(run, step)
                {
                    *f = Some(format!("step {step}: {what}"));
                }
            }
        }
        gate.circuits += 1;
        let [off, on] = &runs;
        gate.misses += on.net.latency_misses();
        match fail {
            [Some(a), Some(_)] => gate.failed.push((seed, a)),
            [Some(a), None] | [None, Some(a)] => gate.disagree.push((seed, a)),
            [None, None] => {
                let (mut a, mut b) = (Vec::new(), Vec::new());
                flows(&off.net, &mut a);
                flows(&on.net, &mut b);
                let differ = worst(&a, &b);
                if differ == 0.0 {
                    gate.identical += 1;
                }
                if differ > gate.worst.0 {
                    gate.worst = (differ, seed);
                }
                let (mut x, mut y) = (Vec::new(), Vec::new());
                states(&off.net, &mut x);
                states(&on.net, &mut y);
                let differ = state_worst(&x, &y);
                if differ > gate.states.0 {
                    gate.states = (differ, seed);
                }
            }
        }
    }
    gate
}

#[cfg(test)]
mod tests;
