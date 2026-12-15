//! The pair contacts' projected Gauss-Seidel sweeps: each contact's rows (its normal and two tangents) as Jacobian
//! rows with their mass-weighted transposes found once a step, so a sweep is dot products and scaled adds (Catto,
//! "Iterative dynamics with temporal coherence", GDC 2005; Erleben, "Velocity-based shock propagation for multibody
//! dynamics animation", *ACM TOG* 26(2), 2007).

use kn_math::{DMat3, DVec3};

use super::{BAUMGARTE, PairContact, SLOP, carrier_of};
use crate::body::Body;

/// One row of a contact along unit `d`: its angular Jacobians on each side (`r × d`), the angular velocity a unit
/// impulse along it gives each side (`I⁻¹ (r × d)`), and the inverse of its effective mass.
#[derive(Clone, Copy, Debug, Default)]
struct Row {
    ja: DVec3,
    jb: DVec3,
    wa: DVec3,
    wb: DVec3,
    k: f64,
}

impl Row {
    fn new(d: DVec3, (ma, iia, ra): (f64, DMat3, DVec3), (mb, iib, rb): (f64, DMat3, DVec3)) -> Self {
        let (ja, jb) = (ra.cross(d), rb.cross(d));
        let (wa, wb) = (iia * ja, iib * jb);
        Self { ja, jb, wa, wb, k: ma + mb + ja.dot(wa) + jb.dot(wb) }
    }

    /// The relative velocity along the row (`d`), `b` against `a`.
    fn speed(&self, d: DVec3, a: &(DVec3, DVec3), b: &(DVec3, DVec3)) -> f64 {
        d.dot(b.0 - a.0) + self.jb.dot(b.1) - self.ja.dot(a.1)
    }
}

/// A contact's constants for a step's sweeps: the slots of its two carriers in the sweep's velocities (a static
/// surface's is the zero slot past the bodies), their inverse masses, its three rows and its bias.
#[derive(Clone, Copy, Debug)]
pub(super) struct Prep {
    sa: usize,
    sb: usize,
    ma: f64,
    mb: f64,
    n: Row,
    t1: Row,
    t2: Row,
    bias: f64,
    moves: bool,
}

/// `c`'s constants, with `inv_m` each body's inverse mass and world inverse inertia (zero where it does not move here)
/// and `fixed_slot` the zero slot.
pub(super) fn prep(c: &PairContact, bodies: &[Body], inv_m: &[(f64, DMat3)], inv_h: f64, fixed_slot: usize) -> Prep {
    let side = |i: usize, p: DVec3| {
        let (m, ii) = inv_m.get(i).copied().unwrap_or((0.0, DMat3::ZERO));
        (m, ii, p - bodies.get(i).map_or(DVec3::ZERO, |b| b.x))
    };
    let ea = if c.body_a == usize::MAX { usize::MAX } else { carrier_of(bodies, c.body_a) };
    let eb = carrier_of(bodies, c.body_b);
    let a = if ea == usize::MAX { (0.0, DMat3::ZERO, DVec3::ZERO) } else { side(ea, c.point_a) };
    let b = side(eb, c.point_b);
    let bias = if c.dist < -SLOP {
        BAUMGARTE * inv_h * (-c.dist - SLOP)
    } else if c.dist > 0.0 {
        -c.dist * inv_h
    } else {
        0.0
    };
    Prep {
        sa: if ea == usize::MAX { fixed_slot } else { ea },
        sb: eb,
        ma: a.0,
        mb: b.0,
        n: Row::new(c.normal, a, b),
        t1: Row::new(c.t1, a, b),
        t2: Row::new(c.t2, a, b),
        bias,
        // Two sides on one carrier push nothing between them (pair contacts are only made between two carriers).
        moves: a.0 + b.0 != 0.0 && ea != eb,
    }
}

/// One Gauss-Seidel update of contact `c` on the sweep's velocities `vel` (one `(v, w)` a slot).
pub(super) fn solve_one(c: &mut PairContact, p: &Prep, vel: &mut [(DVec3, DVec3)]) {
    if !p.moves {
        return;
    }
    let (Some(&a0), Some(&b0)) = (vel.get(p.sa), vel.get(p.sb)) else { return };
    let (mut a, mut b) = (a0, b0);
    let dln = if p.n.k > 0.0 { (p.bias - p.n.speed(c.normal, &a, &b)) / p.n.k } else { 0.0 };
    let new_n = (c.impulse[0] + dln).max(0.0);
    let dn = new_n - c.impulse[0];
    c.impulse[0] = new_n;
    if dn != 0.0 {
        a.0 -= c.normal * (p.ma * dn);
        a.1 -= p.n.wa * dn;
        b.0 += c.normal * (p.mb * dn);
        b.1 += p.n.wb * dn;
    }
    let try1 = c.impulse[1] - if p.t1.k > 0.0 { p.t1.speed(c.t1, &a, &b) / p.t1.k } else { 0.0 };
    let try2 = c.impulse[2] - if p.t2.k > 0.0 { p.t2.speed(c.t2, &a, &b) / p.t2.k } else { 0.0 };
    let lim = c.friction * c.impulse[0];
    // The tangent impulses are an impulse's small components, far from where `hypot`'s scaling matters.
    let mag = (try1 * try1 + try2 * try2).sqrt();
    let (new1, new2) = if mag > lim && mag > 0.0 { (try1 * lim / mag, try2 * lim / mag) } else { (try1, try2) };
    let (d1, d2) = (new1 - c.impulse[1], new2 - c.impulse[2]);
    c.impulse[1] = new1;
    c.impulse[2] = new2;
    if d1 != 0.0 || d2 != 0.0 {
        let lin = c.t1 * d1 + c.t2 * d2;
        a.0 -= lin * p.ma;
        a.1 -= p.t1.wa * d1 + p.t2.wa * d2;
        b.0 += lin * p.mb;
        b.1 += p.t1.wb * d1 + p.t2.wb * d2;
    }
    if let Some(s) = vel.get_mut(p.sa) {
        *s = a;
    }
    if let Some(s) = vel.get_mut(p.sb) {
        *s = b;
    }
}
