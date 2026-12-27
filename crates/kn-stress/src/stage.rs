//! A scene's simulation: one world and the networks coupled to it, stepped together, each phase timed.

use kn_couple::Line;
pub use kn_couple_lod::Split;
use kn_math::Complex;
use kn_physics::{Absorbed, World};

use crate::Coupled;
use crate::hash::Hasher;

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
    /// How many of its steps make one of the scene's controls' (1 but for [`Stage::make_finer`]).
    finer: u64,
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
        Self { world, nets: Vec::new(), ac: Vec::new(), dt, finer: 1, lines: Vec::new() }
    }

    /// Cuts each step from the next on in `times`, its controls as often as before and every network solved at each.
    pub fn make_finer(&mut self, times: u32) {
        self.nets.iter_mut().for_each(|c| c.once_a_frame(false));
        self.ac.iter_mut().for_each(|c| c.once_a_frame(false));
        self.dt /= f64::from(times.max(1));
        self.world.set_step(kn_units::Seconds::new(self.dt));
        self.finer *= u64::from(times.max(1));
    }

    /// The number its parts' controls know the `step`-th of its steps by, if they have their turn before it.
    pub(crate) const fn tick(&self, step: u64) -> Option<u64> {
        if step.is_multiple_of(self.finer) { Some(step / self.finer) } else { None }
    }

    /// One coupled step, in the one step driver's order (`kn_couple_lod::step`): the networks sense, solve and
    /// drive their joints, the world steps, and the networks settle and commit.
    pub fn step(&mut self) -> Split {
        kn_couple_lod::step(&mut self.world, (&mut self.nets, &mut self.ac), &mut self.lines, self.dt)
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
