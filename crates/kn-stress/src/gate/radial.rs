//! The radial path's gate (decisions §40): scene C's harness and random circuits solved by the radial path
//! (`kn-net-core`, `network/component/radial.rs`) and by the general solver alone, side by side, step by step. Each
//! run commits its own answers, so a difference that grew would show; at every step every electric node's potential is
//! compared (within 0.12 µV: the general solver stops within 0.1 µV of its last Newton step plus 1e-9 of the
//! potential, 0.012 µV at 12 V), every element's flow at an electric terminal by its own law (within 1 µA: the general
//! solver's current tolerance, 0.2 ppm of the smallest 5 A fuse), and every element's committed state for any
//! difference but in its numbers (a fuse blown, a relay closed, a fuse's trip time present), which must never differ.
//! The DC harness spike's audit, `kinetic-research/spikes/elec-c`.

use kn_net::{Domain, Network, Settings};

use super::{flows, states};
use crate::composite::Part as _;
use crate::fuzz::circuits::{Drawn, Part, build_with, draw, network_ok};
use crate::rng::Rng;
use crate::scenes::harness::Harness;
use crate::scenes::machine::coupled_world;
use crate::{DT_COUPLED, Stage, time_of};
use kn_units::Seconds;

/// The radial path against the general solver, over a run (or a set of runs).
#[derive(Clone, Debug, Default)]
pub struct RadialGate {
    /// Steps compared.
    pub steps: u64,
    /// The largest difference in an electric node's potential, V, and the step it was at.
    pub volts: (f64, u64),
    /// The largest difference in a heat node's temperature, K.
    pub kelvin: f64,
    /// The largest difference in an element's flow at an electric terminal, A, and the step it was at.
    pub amps: (f64, u64),
    /// The first step at which an element's committed state differed other than in its numbers (a fuse's or a relay's
    /// state, a trip recorded), if one did.
    pub events: Option<u64>,
    /// The largest conservation error at a commit, general and radial, as a multiple of its tolerance
    /// (`Network::imbalance`: every node's, from the elements' own flows at the committed potentials).
    pub imbalance: [f64; 2],
    /// Fuses blown at the end, general and radial (scene C).
    pub blown: [usize; 2],
    /// Solves the radial run's parts made by the radial path, and those handed to the general solver.
    pub radial: (u64, u64),
    /// Steps of random circuits whose answer the general solver did not accept as converged when it was checked
    /// between the solve and the commit (`Network::general_accepts`: its residual or its Newton step from there out
    /// of tolerance), in the general run (its own linear parts' refinements, which take their step unchecked) and in
    /// the radial run.
    pub rejected: [u64; 2],
    /// Runs that failed (a solve unconverged, not finite or out of balance), general and radial, with what failed.
    pub failed: Vec<(u64, String, String)>,
}

impl RadialGate {
    /// Compares two networks after a step.
    fn compare(&mut self, step: u64, general: &Network<f64>, radial: &Network<f64>, buffers: &mut Buffers) {
        self.steps += 1;
        for (worst, net) in self.imbalance.iter_mut().zip([general, radial]) {
            *worst = kn_math::det::max(*worst, net.imbalance());
        }
        for n in general.nodes() {
            let d = (general.potential(n) - radial.potential(n)).abs();
            if general.domain(n) == Some(Domain::Electric) {
                if d > self.volts.0 {
                    self.volts = (d, step);
                }
            } else {
                self.kelvin = kn_math::det::max(self.kelvin, d);
            }
        }
        flows(general, &mut buffers.a);
        flows(radial, &mut buffers.b);
        for (i, (x, y)) in buffers.a.iter().zip(&buffers.b).enumerate() {
            for ((p, q), t) in x.iter().zip(y).zip(general.terminals(i)) {
                if general.domain(*t) == Some(Domain::Electric) && (p - q).abs() > self.amps.0 {
                    self.amps = ((p - q).abs(), step);
                }
            }
        }
        states(general, &mut buffers.x);
        states(radial, &mut buffers.y);
        let shape =
            |s: &str| s.chars().filter(|c| c.is_ascii_alphabetic() && !matches!(c, 'e' | 'E')).collect::<String>();
        if self.events.is_none() && buffers.x.iter().zip(&buffers.y).any(|(p, q)| shape(p) != shape(q)) {
            self.events = Some(step);
        }
    }
}

#[derive(Default)]
struct Buffers {
    a: Vec<Vec<f64>>,
    b: Vec<Vec<f64>>,
    x: Vec<String>,
    y: Vec<String>,
}

/// Scene C at scale `k`, `steps` steps, by the general solver and by the radial path.
#[must_use]
pub fn radial_harness(k: u32, steps: u64) -> RadialGate {
    let mut runs = [false, true].map(|radial| {
        let mut stage = Stage::new(coupled_world());
        let h = Harness::add_with(&mut stage, k, 1, Settings { radial, ..Settings::default() });
        (stage, h)
    });
    let (mut gate, mut buffers) = (RadialGate::default(), Buffers::default());
    for step in 0..steps {
        for (stage, h) in &mut runs {
            h.control(stage, time_of(step, stage.dt), step);
            stage.step();
        }
        let [(general_stage, general_h), (radial_stage, radial_h)] = &runs;
        let (Some(general), Some(radial)) =
            (general_stage.nets.get(general_h.net), radial_stage.nets.get(radial_h.net))
        else {
            break;
        };
        gate.compare(step, &general.net, &radial.net, &mut buffers);
        gate.radial = radial.net.radial_solves();
    }
    let [(general_stage, general_h), (radial_stage, radial_h)] = &runs;
    gate.blown = [general_h.blown(general_stage), radial_h.blown(radial_stage)];
    gate
}

/// A random radial circuit: 2 to 301 nodes, each but the first hung from an earlier one by a resistor (1 µΩ to 1 GΩ),
/// a diode either way, a lamp, a switch, a fuse or a relay's contact (its coil from another node to the reference),
/// and about half with a load or a source to the reference: a lamp, a resistor, a diode either way or a battery (the
/// first node always a battery). The fuzzer's own circuits (`fuzz/circuits.rs`) are mostly looped, and take the
/// general solver.
fn draw_radial(rng: &mut Rng) -> Drawn {
    let n = 2 + rng.below(300);
    let battery = |rng: &mut Rng, a: usize| {
        let cells = u8::try_from(1 + rng.below(12)).unwrap_or(6);
        Part::Battery([a, 0], cells, rng.log_range(1e-4, 1.0), rng.log_range(1.0, 500.0))
    };
    let mut parts = vec![battery(rng, 1)];
    for i in 2..=n {
        let p = 1 + rng.below(i - 1);
        parts.push(match rng.below(7) {
            0 | 1 => Part::Resistor([p, i], rng.log_range(1e-6, 1e9)),
            2 => Part::Diode(if rng.chance(0.5) { [p, i] } else { [i, p] }),
            3 => Part::Lamp([p, i], rng.range(1.0, 100.0)),
            4 => Part::Switch([p, i], rng.chance(0.5)),
            5 => Part::Fuse([p, i], rng.range(1.0, 100.0)),
            _ => Part::Relay([1 + rng.below(i - 1), 0, p, i]),
        });
        if rng.chance(0.5) {
            parts.push(match rng.below(5) {
                0 => Part::Lamp([i, 0], rng.range(1.0, 100.0)),
                1 => Part::Resistor([i, 0], rng.log_range(1e-3, 1e9)),
                2 => Part::Diode([i, 0]),
                3 => Part::Diode([0, i]),
                _ => battery(rng, i),
            });
        }
    }
    Drawn { nodes: n, parts, switching: rng.next_u64() }
}

/// `count` circuits from seed `from` on, `steps` steps each, by the general solver and by the radial path: the
/// fuzzer's circuit seeds (`seed % 4 == 2`) drawn as the fuzzer draws them if `radial_draw` is false, else as radial
/// circuits ([`draw_radial`]) from the same seeds.
#[must_use]
pub fn radial_circuits(from: u64, count: u64, steps: u32, radial_draw: bool) -> RadialGate {
    let (mut gate, mut buffers) = (RadialGate::default(), Buffers::default());
    let seeds = (from..).filter(|s| s % 4 == 2).take(usize::try_from(count).unwrap_or(0));
    for seed in seeds {
        let mut rng = Rng::new(seed);
        let drawn = if radial_draw { draw_radial(&mut rng) } else { draw(&mut rng) };
        let mut runs = [false, true].map(|radial| build_with(&drawn, Settings { radial, ..Settings::default() }));
        let mut fail: [Option<String>; 2] = [None, None];
        for step in 0..steps {
            for (k, (run, f)) in runs.iter_mut().zip(&mut fail).enumerate() {
                run.toggle();
                let solved = run.net.solve(Seconds::new(DT_COUPLED));
                if solved.is_ok()
                    && !run.net.general_accepts()
                    && let Some(r) = gate.rejected.get_mut(k)
                {
                    *r += 1;
                }
                run.net.commit();
                if let Err(what) = network_ok(&run.net, solved) {
                    *f = Some(format!("step {step}: {what}"));
                }
            }
            if fail.iter().any(Option::is_some) {
                break;
            }
            let [general, radial] = &runs;
            gate.compare(u64::from(step), &general.net, &radial.net, &mut buffers);
        }
        let [_, radial] = &runs;
        let (s, f) = radial.net.radial_solves();
        gate.radial = (gate.radial.0 + s, gate.radial.1 + f);
        if let [Some(_), _] | [_, Some(_)] = fail {
            let [a, b] = fail.map(Option::unwrap_or_default);
            gate.failed.push((seed, a, b));
        }
    }
    gate
}
