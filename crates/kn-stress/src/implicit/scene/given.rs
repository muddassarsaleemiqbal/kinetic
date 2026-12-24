//! An island whose machine someone else works: a site's crane, on the site's clock, its brakes put on and its joints
//! locked and let go (`crate::lod`).

use kn_implicit::Solver;
use kn_net::Network;
use kn_physics::{JointId, World};

use super::{Driver, ImplicitIsland};
use crate::Coupled;

impl ImplicitIsland {
    /// What stands in `world`, with the network that drives it, on one thread.
    pub(crate) fn given(world: &World, coupled: Coupled<f64>, counts: (usize, usize, usize, usize)) -> Self {
        let mut island = Self::from_world(world, coupled, Driver::Given, counts, 1);
        island.coupled.net.set_parallel(false);
        island
    }

    /// Its network, to work its controls.
    pub(crate) const fn net_mut(&mut self) -> &mut Network<f64> {
        &mut self.coupled.net
    }

    /// The solver, to put its brakes on and let them off.
    pub(crate) const fn solver_mut(&mut self) -> &mut Solver {
        &mut self.solver
    }

    /// The solver's number for `joint`, and whether it turns; `None` for one the solver has no use for.
    pub(crate) fn joint(&self, joint: JointId) -> Option<(usize, bool)> {
        self.map.get(joint.index()).copied().flatten()
    }

    /// Its network's solves that failed and that did not settle.
    pub(crate) const fn solve_faults(&self) -> (u32, u32) {
        (self.coupled.failures, self.coupled.unconverged)
    }

    /// Whether every one of its bodies is somewhere.
    pub(crate) fn is_sound(&self) -> bool {
        (0..self.shapes.len()).all(|i| self.solver.body_pose(i).0.is_finite())
    }
}
