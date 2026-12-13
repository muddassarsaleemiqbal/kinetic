//! A scene's simulation: one world and the networks coupled to it, stepped together, each phase timed.

use std::time::Instant;

use rayon::prelude::*;

use kn_couple::Line;
use kn_math::Complex;
use kn_physics::{Absorbed, World};

use crate::Coupled;
use crate::hash::Hasher;

/// Where one step's time went, wall clock, ms.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Split {
    /// The multibody world's step.
    pub physics: f64,
    /// The networks' solves and commits.
    pub networks: f64,
    /// The ports: sensing, drive lines, settling.
    pub coupling: f64,
    /// The scene's own work before the step: its controls, and scene I's weld solves.
    pub control: f64,
    /// Whether a switch, fuse, relay, breaker or fault changed the networks' topology this step.
    pub event: bool,
}

impl Split {
    /// The step's whole time.
    #[must_use]
    pub fn total(&self) -> f64 {
        self.physics + self.networks + self.coupling + self.control
    }

    /// Adds another step's.
    pub fn add(&mut self, other: &Self) {
        self.physics += other.physics;
        self.networks += other.networks;
        self.coupling += other.coupling;
        self.control += other.control;
        self.event |= other.event;
    }
}

/// Milliseconds since `t`.
fn ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1e3
}

/// A world and its coupled networks.
pub struct Stage {
    /// The world.
    pub world: World,
    /// The real-valued networks (DC, fluids, heat).
    pub nets: Vec<Coupled<f64>>,
    /// The AC phasor networks.
    pub ac: Vec<Coupled<Complex>>,
    /// The step, s.
    pub dt: f64,
    lines: Vec<Line>,
}

impl Stage {
    /// A stage over `world`, stepped at its step.
    #[must_use]
    ///
    /// The networks step with the world's own step: a stage stepped at another length read each port's mean rate over
    /// the wrong time, and a light rotor on a 60 Hz world coupled at 1/240 s rang to 1e8 rad/s (issue #70).
    pub fn new(world: World) -> Self {
        let dt = world.settings().step.value();
        Self { world, nets: Vec::new(), ac: Vec::new(), dt, lines: Vec::new() }
    }

    /// One coupled step. Independent networks are solved in parallel; each is deterministic on its own, so the
    /// results never depend on the threads.
    pub fn step(&mut self) -> Split {
        let mut split = Split::default();
        let dt = self.dt;
        // One network and no AC: solved beside the contact search and committed beside the readout, on the world's
        // pool (`World::step_coupled`), bit for bit as the steps below in turn.
        if self.ac.is_empty()
            && let [net] = self.nets.as_mut_slice()
            && net.ports() > 0
        {
            let start = Instant::now();
            net.sense(&self.world);
            let awake = net.drives_awake(&self.world);
            split.coupling = ms(start);
            let lines = &mut self.lines;
            let networks = &mut split.networks;
            let coupling = &mut split.coupling;
            self.world.step_coupled(
                awake,
                || {
                    let t = Instant::now();
                    net.solve(dt);
                    *networks += ms(t);
                    (net, networks, coupling)
                },
                |world, (net, _, c)| {
                    let t = Instant::now();
                    lines.clear();
                    net.drive(lines);
                    kn_couple::apply(world, lines);
                    **c += ms(t);
                },
                |world, (net, _, c)| {
                    let t = Instant::now();
                    net.settle(world, dt);
                    **c += ms(t);
                },
                |(net, networks, _)| {
                    let t = Instant::now();
                    net.commit();
                    *networks += ms(t);
                },
            );
            // The overlapped time is charged to the networks once; physics is the rest of the wall time.
            split.physics = ms(start) - split.networks - split.coupling;
            return split;
        }
        // The networks run on every thread, whatever pool the world's step left this thread in (`kn_physics::wide`).
        let (nets, ac, world) = (&mut self.nets, &mut self.ac, &self.world);
        kn_physics::wide(|| {
            let t = Instant::now();
            nets.par_iter_mut().for_each(|c| c.sense(world));
            ac.par_iter_mut().for_each(|c| c.sense(world));
            split.coupling += ms(t);
            let t = Instant::now();
            nets.par_iter_mut().for_each(|c| {
                kn_physics::profile::phase("task: network solve", || c.solve(dt));
            });
            ac.par_iter_mut().for_each(|c| {
                kn_physics::profile::phase("task: network solve", || c.solve(dt));
            });
            split.networks += ms(t);
        });
        let t = Instant::now();
        self.lines.clear();
        for c in &self.nets {
            c.drive(&mut self.lines);
        }
        for c in &self.ac {
            c.drive(&mut self.lines);
        }
        kn_couple::apply(&mut self.world, &self.lines);
        split.coupling += ms(t);
        let t = Instant::now();
        self.world.step();
        split.physics += ms(t);
        let (nets, ac, world) = (&mut self.nets, &mut self.ac, &self.world);
        kn_physics::wide(|| {
            let t = Instant::now();
            nets.par_iter_mut().for_each(|c| c.settle(world, dt));
            ac.par_iter_mut().for_each(|c| c.settle(world, dt));
            split.coupling += ms(t);
            let t = Instant::now();
            nets.par_iter_mut().for_each(|c| kn_physics::profile::phase("task: network commit", || c.commit()));
            ac.par_iter_mut().for_each(|c| kn_physics::profile::phase("task: network commit", || c.commit()));
            split.networks += ms(t);
        });
        split
    }

    /// Takes in `other`, a stage stepped apart from this one until now (`World::absorb`): its world joins this one's
    /// and its networks follow this one's, their ports renumbered. Each network is solved on its own, so a network
    /// goes on as it would have on its own stage.
    ///
    /// # Errors
    ///
    /// The world's ([`kn_physics::AbsorbError`]), or a step of another length, with `other` given back; this stage
    /// is left as it was.
    pub fn absorb(&mut self, other: Self) -> Result<Absorbed, (kn_physics::AbsorbError, Box<Self>)> {
        if self.dt.to_bits() != other.dt.to_bits() {
            return Err((kn_physics::AbsorbError::Settings, Box::new(other)));
        }
        let ids = match self.world.absorb(&other.world) {
            Ok(ids) => ids,
            Err(e) => return Err((e, Box::new(other))),
        };
        for mut c in other.nets {
            c.renumber(&ids);
            self.nets.push(c);
        }
        for mut c in other.ac {
            c.renumber(&ids);
            self.ac.push(c);
        }
        Ok(ids)
    }

    /// Adds the world's and every network's state to a hash.
    pub fn hash_into(&self, h: &mut Hasher) {
        h.world(&self.world);
        for c in &self.nets {
            h.network(&c.net);
        }
        for c in &self.ac {
            h.network(&c.net);
        }
    }

    /// Nodes and elements over every network.
    #[must_use]
    pub fn network_size(&self) -> (usize, usize) {
        let dc = self.nets.iter().map(|c| (c.net.node_count(), c.net.element_count()));
        let ac = self.ac.iter().map(|c| (c.net.node_count(), c.net.element_count()));
        dc.chain(ac).fold((0, 0), |(n, e), (a, b)| (n + a, e + b))
    }

    /// Failed and unconverged solves over every network.
    #[must_use]
    pub fn solve_faults(&self) -> (u32, u32) {
        let dc = self.nets.iter().map(|c| (c.failures, c.unconverged));
        let ac = self.ac.iter().map(|c| (c.failures, c.unconverged));
        dc.chain(ac).fold((0, 0), |(f, u), (a, b)| (f + a, u + b))
    }

    /// Solves and commits that converged only in short steps, and parts that could not be factorised, over every
    /// network.
    #[must_use]
    pub fn short_steps(&self) -> (u32, u32) {
        let dc = self.nets.iter().map(|c| (c.short_stepped, c.singular));
        let ac = self.ac.iter().map(|c| (c.short_stepped, c.singular));
        dc.chain(ac).fold((0, 0), |(s, g), (a, b)| (s + a, g + b))
    }

    /// The largest conservation error at any network's last commit, as a multiple of its tolerance.
    #[must_use]
    pub fn imbalance(&self) -> f64 {
        let dc = self.nets.iter().map(|c| c.net.imbalance());
        let ac = self.ac.iter().map(|c| c.net.imbalance());
        dc.chain(ac).fold(0.0, kn_math::det::max)
    }
}
