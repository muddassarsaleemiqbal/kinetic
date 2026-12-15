//! A step's pair-contact sweeps: the contacts' constants found once (`pgs.rs`), their order colour by colour
//! (`colour.rs`), and the projected Gauss-Seidel sweeps over them. With the `profile` feature it also measures how far
//! from converged the sweeps left the step: what one more point-by-point sweep would change.

use kn_math::{DMat3, DVec3};

use super::{PairContact, colour, pgs};
use crate::body::Body;

/// Velocity PGS sweeps per step for dynamic pair contacts and loose bodies.
pub(super) const PGS_ITERS: usize = 12;

/// The sweeps' scratch, kept between steps so a step allocates nothing.
#[derive(Clone, Debug, Default)]
pub(super) struct Sweeps {
    /// Each contact's constants, in the sweeps' order.
    prep: Vec<pgs::Prep>,
    /// The contacts' impulses while the sweeps run, side by side in the sweeps' order as `prep` is.
    imp: Vec<[f64; 3]>,
    /// The sweeps' order (contact indices) and its scratch.
    order: Vec<usize>,
    colours: Vec<usize>,
    masks: Vec<u64>,
    /// The residual probe's copies (`profile` only).
    probe_vel: Vec<(DVec3, DVec3)>,
    probe_imp: Vec<[f64; 3]>,
}

impl Sweeps {
    /// Runs the step's sweeps over `contacts` on `vel` (the bodies' velocities and a last zero slot for static
    /// surfaces, `fixed_slot`), leaving each contact's impulse in it. `inv_m` is each body's inverse mass and world
    /// inverse inertia (zero where it does not move here).
    pub(super) fn run(
        &mut self,
        contacts: &mut [PairContact],
        bodies: &[Body],
        inv_m: &[(f64, DMat3)],
        inv_h: f64,
        vel: &mut [(DVec3, DVec3)],
        fixed_slot: usize,
    ) {
        colour::order(
            contacts.iter().map(|c| pgs::slots(c, bodies, fixed_slot)),
            fixed_slot,
            &mut self.masks,
            &mut self.colours,
            &mut self.order,
        );
        self.prep.clear();
        self.prep.extend(
            self.order.iter().filter_map(|&i| contacts.get(i)).map(|c| pgs::prep(c, bodies, inv_m, inv_h, fixed_slot)),
        );
        self.imp.clear();
        self.imp.extend(self.order.iter().filter_map(|&i| contacts.get(i).map(|c| c.impulse)));
        for _ in 0..PGS_ITERS {
            sweep(&self.prep, &mut self.imp, vel);
        }
        if kn_math::profile::ENABLED {
            self.probe(vel);
        }
        for (&i, imp) in self.order.iter().zip(&self.imp) {
            if let Some(c) = contacts.get_mut(i) {
                c.impulse = *imp;
            }
        }
    }

    /// Counts what one more point-by-point sweep would change: the largest change of a body's velocity (µm/s) and
    /// angular velocity (µrad/s), summed over the steps, and the steps where the first passes 1 and 10 mm/s.
    fn probe(&mut self, vel: &[(DVec3, DVec3)]) {
        self.probe_vel.clear();
        self.probe_vel.extend_from_slice(vel);
        self.probe_imp.clear();
        self.probe_imp.extend_from_slice(&self.imp);
        sweep(&self.prep, &mut self.probe_imp, &mut self.probe_vel);
        let (mut dv, mut dw) = (0.0_f64, 0.0_f64);
        for (a, b) in vel.iter().zip(&self.probe_vel) {
            dv = dv.max((b.0 - a.0).length());
            dw = dw.max((b.1 - a.1).length());
        }
        let micro = |x: f64| format!("{:.0}", x * 1e6).parse::<u64>().unwrap_or(0);
        kn_math::profile::count("pairs: residual dv um/s (max a step)", micro(dv));
        kn_math::profile::count("pairs: residual dw urad/s (max a step)", micro(dw));
        kn_math::profile::count("pairs: residual dv > 1 mm/s (steps)", u64::from(dv > 1e-3));
        kn_math::profile::count("pairs: residual dv > 10 mm/s (steps)", u64::from(dv > 1e-2));
    }
}

/// One Gauss-Seidel sweep over the contacts with constants `prep` and impulses `imp`.
fn sweep(prep: &[pgs::Prep], imp: &mut [[f64; 3]], vel: &mut [(DVec3, DVec3)]) {
    for (p, i) in prep.iter().zip(imp.iter_mut()) {
        pgs::solve_one(p, i, vel);
    }
}
