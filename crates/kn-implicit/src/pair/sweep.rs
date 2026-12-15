//! A step's pair-contact sweeps: the contacts grouped by face (a run of points between the same two bodies with one
//! normal and friction), each point's normal row and each face's grip (its friction as one coupled unit, `grip.rs`)
//! found once (`pgs.rs`), the faces in order colour by colour (`colour.rs`), and projected Gauss-Seidel sweeps over
//! them: a face's points' normal rows, then its grip. With the `profile` feature it also measures how far from
//! converged the sweeps left the step.

use kn_math::{DMat3, DVec3};

use super::{PairContact, colour, grip, pgs};
use crate::body::Body;

/// Velocity PGS sweeps per step for dynamic pair contacts and loose bodies.
pub(super) const PGS_ITERS: usize = 12;

/// One face of a sweep: its points (from `start` in the sweep's order) and its grip.
#[derive(Clone, Copy, Debug)]
struct Face {
    start: usize,
    points: usize,
    grip: grip::Grip,
}

/// The sweeps' scratch, kept between steps so a step allocates nothing.
#[derive(Clone, Debug, Default)]
pub(super) struct Sweeps {
    /// Each contact's constants and its share of its face's grip, in the sweeps' order, and the faces in that order.
    prep: Vec<pgs::Prep>,
    shares: Vec<grip::Share>,
    faces: Vec<Face>,
    /// The contacts' impulses while the sweeps run, side by side in the sweeps' order as `prep` is (their tangents
    /// carried by the faces' grips, `grips`, until the sweeps end), and the warm start's tangents before the grips
    /// took them.
    imp: Vec<[f64; 3]>,
    grips: Vec<[f64; 3]>,
    warm: Vec<[f64; 3]>,
    /// The contacts' indices in the sweeps' order.
    at: Vec<usize>,
    /// The faces (first contact and count), their order and its scratch.
    runs: Vec<(usize, usize)>,
    order: Vec<usize>,
    colours: Vec<usize>,
    masks: Vec<u64>,
    /// The residual probe's copies (`profile` only).
    probe_vel: Vec<(DVec3, DVec3)>,
    probe_imp: Vec<[f64; 3]>,
    probe_grips: Vec<[f64; 3]>,
}

impl Sweeps {
    /// Runs the step's sweeps over `contacts` on `vel` (the bodies' velocities and a last zero slot for static
    /// surfaces, `fixed_slot`), leaving each contact's impulse in it. `inv_m` is each body's inverse mass and world
    /// inverse inertia (zero where it does not move here). The contacts' warm-start impulses are already in `vel`.
    pub(super) fn run(
        &mut self,
        contacts: &mut [PairContact],
        bodies: &[Body],
        inv_m: &[(f64, DMat3)],
        inv_h: f64,
        vel: &mut [(DVec3, DVec3)],
        fixed_slot: usize,
    ) {
        self.group(contacts);
        colour::order(
            self.runs.iter().map(|&(s, _)| {
                contacts.get(s).map_or((fixed_slot, fixed_slot), |c| pgs::slots(c, bodies, fixed_slot))
            }),
            fixed_slot,
            &mut self.masks,
            &mut self.colours,
            &mut self.order,
        );
        self.prep.clear();
        self.shares.clear();
        self.faces.clear();
        self.imp.clear();
        self.grips.clear();
        self.at.clear();
        for &(s, n) in self.order.iter().filter_map(|&r| self.runs.get(r)) {
            let Some(face) = contacts.get(s..s + n) else { continue };
            let start = self.prep.len();
            let Some(grip) = grip::Grip::new(face, bodies, inv_m, fixed_slot, &mut self.shares) else { continue };
            self.prep.extend(face.iter().map(|c| pgs::prep(c, bodies, inv_m, inv_h, fixed_slot)));
            self.imp.extend(face.iter().map(|c| c.impulse));
            self.at.extend(s..s + n);
            // The warm start's tangent impulses are taken as the grip carries them: what it cannot carry (forces among
            // the points that sum to nothing) is taken back off the velocities.
            let (Some(prep), Some(imp), Some(shares)) =
                (self.prep.get(start..), self.imp.get_mut(start..), self.shares.get(start..))
            else {
                continue;
            };
            let g = grip.gather(imp, shares);
            self.warm.clear();
            self.warm.extend_from_slice(imp);
            grip.spread_to(g, imp, shares);
            for ((p, o), i) in prep.iter().zip(&self.warm).zip(imp.iter()) {
                pgs::push_tangent(p, (i[1] - o[1], i[2] - o[2]), vel);
            }
            self.grips.push(g);
            self.faces.push(Face { start, points: n, grip });
        }
        let iters: usize = std::env::var("TEMP_ITERS").ok().and_then(|s| s.parse().ok()).unwrap_or(PGS_ITERS);
        for _ in 0..iters {
            sweep(&self.faces, &self.prep, &self.shares, &mut self.imp, &mut self.grips, vel);
        }
        if kn_math::profile::ENABLED {
            self.probe(vel);
        }
        spread(&self.faces, &self.grips, &self.shares, &mut self.imp);
        for (&i, imp) in self.at.iter().zip(&self.imp) {
            if let Some(c) = contacts.get_mut(i) {
                c.impulse = *imp;
            }
        }
    }

    /// Groups `contacts` into faces: runs of points between the same two bodies with one normal and friction.
    fn group(&mut self, contacts: &[PairContact]) {
        self.runs.clear();
        let mut start = 0;
        for (i, c) in contacts.iter().enumerate() {
            let same = contacts.get(start).is_some_and(|s| {
                (s.body_a, s.body_b) == (c.body_a, c.body_b) && s.normal == c.normal && s.friction == c.friction
            });
            if !same {
                self.runs.push((start, i - start));
                start = i;
            }
        }
        if start < contacts.len() {
            self.runs.push((start, contacts.len() - start));
        }
    }

    /// Counts how far from converged the sweeps left the step, as the largest change of a body's velocity (µm/s) and
    /// angular velocity (µrad/s), summed over the steps, and the steps where the first passes 1 and 10 mm/s: what one
    /// more sweep would change (`next`), and the distance to the solution [`REFERENCE`] more sweeps reach (`converged`).
    fn probe(&mut self, vel: &[(DVec3, DVec3)]) {
        self.probe_vel.clear();
        self.probe_vel.extend_from_slice(vel);
        self.probe_imp.clear();
        self.probe_imp.extend_from_slice(&self.imp);
        self.probe_grips.clear();
        self.probe_grips.extend_from_slice(&self.grips);
        let (faces, prep, shares) = (&self.faces, &self.prep, &self.shares);
        sweep(faces, prep, shares, &mut self.probe_imp, &mut self.probe_grips, &mut self.probe_vel);
        report("next", vel, &self.probe_vel);
        for _ in 1..REFERENCE {
            sweep(faces, prep, shares, &mut self.probe_imp, &mut self.probe_grips, &mut self.probe_vel);
        }
        report("converged", vel, &self.probe_vel);
    }
}

/// Writes each face's grip onto its points' tangent impulses.
fn spread(faces: &[Face], grips: &[[f64; 3]], shares: &[grip::Share], imp: &mut [[f64; 3]]) {
    for (f, &g) in faces.iter().zip(grips) {
        let range = f.start..f.start + f.points;
        if let (Some(imp), Some(shares)) = (imp.get_mut(range.clone()), shares.get(range)) {
            f.grip.spread_to(g, imp, shares);
        }
    }
}

/// One Gauss-Seidel sweep: each face's points' normal rows, then its grip. Returns the square of the largest change
/// it made to a contact's relative velocity.
fn sweep(
    faces: &[Face],
    prep: &[pgs::Prep],
    shares: &[grip::Share],
    imp: &mut [[f64; 3]],
    grips: &mut [[f64; 3]],
    vel: &mut [(DVec3, DVec3)],
) -> f64 {
    let mut worst = 0.0_f64;
    for (f, g) in faces.iter().zip(grips.iter_mut()) {
        let range = f.start..f.start + f.points;
        let (Some(prep), Some(imp), Some(shares)) =
            (prep.get(range.clone()), imp.get_mut(range.clone()), shares.get(range))
        else {
            continue;
        };
        let (mut load, mut moment) = (0.0, 0.0);
        for ((p, i), s) in prep.iter().zip(imp.iter_mut()).zip(shares) {
            worst = worst.max(pgs::solve_normal(p, &mut i[0], vel));
            load += i[0];
            moment += i[0] * s.reach;
        }
        worst = worst.max(f.grip.solve(g, load, moment, vel));
    }
    worst
}

/// The sweeps the residual probe's reference solution takes.
const REFERENCE: usize = 400;

/// Counts the largest change from `vel` to `after` of a body's velocity (µm/s) and angular velocity (µrad/s), and
/// whether the first passes 1 and 10 mm/s, under `what`.
fn report(what: &str, vel: &[(DVec3, DVec3)], after: &[(DVec3, DVec3)]) {
    let (mut dv, mut dw) = (0.0_f64, 0.0_f64);
    for (a, b) in vel.iter().zip(after) {
        dv = dv.max((b.0 - a.0).length());
        dw = dw.max((b.1 - a.1).length());
    }
    let micro = |x: f64| format!("{:.0}", x * 1e6).parse::<u64>().unwrap_or(0);
    kn_math::profile::count(&format!("pairs: residual {what} dv um/s (max a step)"), micro(dv));
    kn_math::profile::count(&format!("pairs: residual {what} dw urad/s (max a step)"), micro(dw));
    kn_math::profile::count(&format!("pairs: residual {what} dv > 1 mm/s (steps)"), u64::from(dv > 1e-3));
    kn_math::profile::count(&format!("pairs: residual {what} dv > 10 mm/s (steps)"), u64::from(dv > 1e-2));
}
