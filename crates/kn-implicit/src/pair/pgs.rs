//! The pair contacts' projected Gauss-Seidel sweeps: each contact's rows (its normal and two tangents) as Jacobian
//! rows with their mass-weighted transposes found once a step, so a sweep is dot products and scaled adds (Catto,
//! "Iterative dynamics with temporal coherence", GDC 2005; Erleben, "Velocity-based shock propagation for multibody
//! dynamics animation", *ACM TOG* 26(2), 2007). A sweep reads only a contact's constants and its three impulses,
//! kept side by side, and multiplies by each row's inverse effective mass found once a step.

use kn_math::{DMat3, DVec3};

use super::{BAUMGARTE, PairContact, SLOP, carrier_of};
use crate::body::Body;

/// One row of a contact along unit `d`: its direction, its angular Jacobians on each side (`r × d`), the angular
/// velocity a unit impulse along it gives each side (`I⁻¹ (r × d)`), and its effective mass (the inverse of
/// `k = 1/mₐ + 1/m_b + (r × d)ᵀ I⁻¹ (r × d)` over both sides; zero where `k` is not positive).
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Row {
    pub(super) d: DVec3,
    pub(super) ja: DVec3,
    pub(super) jb: DVec3,
    pub(super) wa: DVec3,
    pub(super) wb: DVec3,
    mass: f64,
}

impl Row {
    fn new(d: DVec3, (ma, iia, ra): (f64, DMat3, DVec3), (mb, iib, rb): (f64, DMat3, DVec3)) -> Self {
        let (ja, jb) = (ra.cross(d), rb.cross(d));
        let (wa, wb) = (iia * ja, iib * jb);
        let k = ma + mb + ja.dot(wa) + jb.dot(wb);
        Self { d, ja, jb, wa, wb, mass: if k > 0.0 { 1.0 / k } else { 0.0 } }
    }

    /// The relative velocity along the row, `b` against `a`.
    pub(super) fn speed(&self, a: &(DVec3, DVec3), b: &(DVec3, DVec3)) -> f64 {
        self.d.dot(b.0 - a.0) + self.jb.dot(b.1) - self.ja.dot(a.1)
    }
}

/// A contact's constants for a step's sweeps: the slots of its two carriers in the sweep's velocities (a static
/// surface's is the zero slot past the bodies), their inverse masses, its three rows, its bias and its friction
/// coefficient.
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
    friction: f64,
    moves: bool,
}

/// `c`'s two velocity slots: its carriers', or `fixed_slot` for a static surface's side.
pub(super) fn slots(c: &PairContact, bodies: &[Body], fixed_slot: usize) -> (usize, usize) {
    let sa = if c.body_a == usize::MAX { fixed_slot } else { carrier_of(bodies, c.body_a) };
    (sa, carrier_of(bodies, c.body_b))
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
        friction: c.friction,
        // Two sides on one carrier push nothing between them (pair contacts are only made between two carriers).
        moves: a.0 + b.0 != 0.0 && ea != eb,
    }
}

/// One Gauss-Seidel update of a contact with constants `p` and impulses `imp` (normal, then the two tangents) on the
/// sweep's velocities `vel` (one `(v, w)` a slot).
pub(super) fn solve_one(p: &Prep, imp: &mut [f64; 3], vel: &mut [(DVec3, DVec3)]) {
    if !p.moves {
        return;
    }
    let (Some(&a0), Some(&b0)) = (vel.get(p.sa), vel.get(p.sb)) else { return };
    let (mut a, mut b) = (a0, b0);
    let [old_n, old1, old2] = *imp;
    let new_n = (old_n + (p.bias - p.n.speed(&a, &b)) * p.n.mass).max(0.0);
    let dn = new_n - old_n;
    if dn != 0.0 {
        a.0 -= p.n.d * (p.ma * dn);
        a.1 -= p.n.wa * dn;
        b.0 += p.n.d * (p.mb * dn);
        b.1 += p.n.wb * dn;
    }
    let try1 = old1 - p.t1.speed(&a, &b) * p.t1.mass;
    let try2 = old2 - p.t2.speed(&a, &b) * p.t2.mass;
    let lim = p.friction * new_n;
    // The tangent impulses are an impulse's small components, far from where `hypot`'s scaling matters.
    let mag = (try1 * try1 + try2 * try2).sqrt();
    let (new1, new2) = if mag > lim && mag > 0.0 { (try1 * lim / mag, try2 * lim / mag) } else { (try1, try2) };
    let (d1, d2) = (new1 - old1, new2 - old2);
    *imp = [new_n, new1, new2];
    if d1 != 0.0 || d2 != 0.0 {
        let lin = p.t1.d * d1 + p.t2.d * d2;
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

/// The normal row's update alone of a contact with constants `p` and normal impulse `imp_n` (a face's points, whose
/// friction its grip takes, `grip.rs`). Returns the square of the update's size as a speed, as [`solve_one`] does.
pub(super) fn solve_normal(p: &Prep, imp_n: &mut f64, vel: &mut [(DVec3, DVec3)]) -> f64 {
    if !p.moves {
        return 0.0;
    }
    let (Some(&a), Some(&b)) = (vel.get(p.sa), vel.get(p.sb)) else { return 0.0 };
    let old = *imp_n;
    let new = (old + (p.bias - p.n.speed(&a, &b)) * p.n.mass).max(0.0);
    let dn = new - old;
    *imp_n = new;
    if dn != 0.0 {
        if let Some(s) = vel.get_mut(p.sa) {
            s.0 -= p.n.d * (p.ma * dn);
            s.1 -= p.n.wa * dn;
        }
        if let Some(s) = vel.get_mut(p.sb) {
            s.0 += p.n.d * (p.mb * dn);
            s.1 += p.n.wb * dn;
        }
    }
    let m = p.ma + p.mb;
    dn * dn * m * m
}

/// Applies a change `(d1, d2)` of a contact's tangent impulses to the sweep's velocities.
pub(super) fn push_tangent(p: &Prep, (d1, d2): (f64, f64), vel: &mut [(DVec3, DVec3)]) {
    if !p.moves || (d1 == 0.0 && d2 == 0.0) {
        return;
    }
    let lin = p.t1.d * d1 + p.t2.d * d2;
    if let Some(s) = vel.get_mut(p.sa) {
        s.0 -= lin * p.ma;
        s.1 -= p.t1.wa * d1 + p.t2.wa * d2;
    }
    if let Some(s) = vel.get_mut(p.sb) {
        s.0 += lin * p.mb;
        s.1 += p.t1.wb * d1 + p.t2.wb * d2;
    }
}
