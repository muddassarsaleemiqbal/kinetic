//! A step's pair-contact sweeps: the contacts grouped by face (a run of points between the same two bodies with one
//! normal and friction), each point's normal row and each face's grip (its friction as one coupled unit, `grip.rs`)
//! found once (`pgs.rs`), the faces in order colour by colour (`colour.rs`), and projected Gauss-Seidel sweeps over
//! them: a face's points' normal rows, then its grip, until a sweep changes no contact's relative velocity by more
//! than [`STILL`] or [`PGS_ITERS`] have run.

use kn_math::{DMat3, DVec3};

use super::{PairContact, colour, grip, pgs};
use crate::body::Body;

/// The most velocity sweeps a step for dynamic pair contacts and loose bodies.
pub(super) const PGS_ITERS: usize = 12;
/// A sweep that changes no contact's relative velocity by more than this (m/s) ends the step's sweeps: a hundredth of
/// what one more sweep still changes after twelve on B-pickups' landing (about 1.4 mm/s a step at its largest).
const STILL: f64 = 1e-5;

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
    /// Each contact's normal row and its share of its face's grip, in the sweeps' order, and the faces in that order.
    prep: Vec<pgs::Point>,
    shares: Vec<grip::Share>,
    faces: Vec<Face>,
    /// The contacts' impulses while the sweeps run, side by side in the sweeps' order as `prep` is (their tangents
    /// carried by the faces' grips, `grips`, until the sweeps end).
    imp: Vec<[f64; 3]>,
    grips: Vec<[f64; 3]>,
    /// The contacts' indices in the sweeps' order.
    at: Vec<usize>,
    /// The faces (first contact and count), their order and its scratch.
    runs: Vec<(usize, usize)>,
    order: Vec<usize>,
    colours: Vec<usize>,
    masks: Vec<u64>,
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
            self.runs
                .iter()
                .map(|&(s, _)| contacts.get(s).map_or((fixed_slot, fixed_slot), |c| pgs::slots(c, bodies, fixed_slot))),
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
        let setup = grip::Setup { bodies, inv_m, inv_h, fixed_slot };
        for &(s, n) in self.order.iter().filter_map(|&r| self.runs.get(r)) {
            let Some(face) = contacts.get(s..s + n) else { continue };
            let start = self.prep.len();
            let mut points = grip::Points { rows: &mut self.prep, shares: &mut self.shares, imp: &mut self.imp };
            let Some((grip, g)) = grip::Grip::new(face, &setup, &mut points, vel) else {
                self.prep.truncate(start);
                self.shares.truncate(start);
                self.imp.truncate(start);
                continue;
            };
            self.at.extend(s..s + n);
            self.grips.push(g);
            self.faces.push(Face { start, points: n, grip });
        }
        let mut sweeps = 0;
        while sweeps < PGS_ITERS {
            sweeps += 1;
            if sweep(&self.faces, &self.prep, &self.shares, &mut self.imp, &mut self.grips, vel) <= STILL * STILL {
                break;
            }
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
    prep: &[pgs::Point],
    shares: &[grip::Share],
    imp: &mut [[f64; 3]],
    grips: &mut [[f64; 3]],
    vel: &mut [(DVec3, DVec3)],
) -> f64 {
    let mut worst = 0.0_f64;
    for (f, g) in faces.iter().zip(grips.iter_mut()) {
        let range = f.start..f.start + f.points;
        if let (Some(prep), Some(imp), Some(shares)) =
            (prep.get(range.clone()), imp.get_mut(range.clone()), shares.get(range))
        {
            worst = worst.max(f.grip.sweep(prep, shares, imp, g, vel));
        }
    }
    worst
}
