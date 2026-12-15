//! The pair contacts' normal rows for the projected Gauss-Seidel sweeps: each point's angular Jacobians on each side
//! and their mass-weighted transposes found once a step, so a sweep is dot products and scaled adds (Catto, "Iterative
//! dynamics with temporal coherence", GDC 2005; Erleben, "Velocity-based shock propagation for multibody dynamics
//! animation", *ACM TOG* 26(2), 2007). A face's points share its normal, its two carriers and their masses (`grip.rs`
//! keeps those), so a point holds only what is its own.

use kn_math::{DMat3, DVec3};

use super::{BAUMGARTE, PairContact, SLOP, carrier_of};
use crate::body::Body;

/// A row along unit `d` on two sides: its direction, its angular Jacobians on each side (`r × d`) and the angular
/// velocity a unit impulse along it gives each side (`I⁻¹ (r × d)`).
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Row {
    pub(super) d: DVec3,
    pub(super) ja: DVec3,
    pub(super) jb: DVec3,
    pub(super) wa: DVec3,
    pub(super) wb: DVec3,
}

impl Row {
    /// The relative velocity along the row, `b` against `a`.
    pub(super) fn speed(&self, a: &(DVec3, DVec3), b: &(DVec3, DVec3)) -> f64 {
        self.d.dot(b.0 - a.0) + self.jb.dot(b.1) - self.ja.dot(a.1)
    }
}

/// A side of a contact: its inverse mass, world inverse inertia and centre.
pub(super) type Side = (f64, DMat3, DVec3);

/// A point's normal row: its angular Jacobians and their turns on each side, its effective mass (the inverse of
/// `k = 1/mₐ + 1/m_b + (r × n)ᵀ I⁻¹ (r × n)` over both sides, zero where `k` is not positive) and its bias.
#[derive(Clone, Copy, Debug)]
pub(super) struct Point {
    ja: DVec3,
    jb: DVec3,
    wa: DVec3,
    wb: DVec3,
    mass: f64,
    bias: f64,
}

/// `c`'s two velocity slots: its carriers', or `fixed_slot` for a static surface's side.
pub(super) fn slots(c: &PairContact, bodies: &[Body], fixed_slot: usize) -> (usize, usize) {
    let sa = if c.body_a == usize::MAX { fixed_slot } else { carrier_of(bodies, c.body_a) };
    (sa, carrier_of(bodies, c.body_b))
}

/// The normal speed a contact at separation `dist` aims for: apart at a fraction of its depth past the slop
/// (Baumgarte), or closing by at most its gap within the step (a speculative contact).
pub(super) fn bias(dist: f64, inv_h: f64) -> f64 {
    if dist < -SLOP {
        BAUMGARTE * inv_h * (-dist - SLOP)
    } else if dist > 0.0 {
        -dist * inv_h
    } else {
        0.0
    }
}

impl Point {
    /// `c`'s normal row on sides `a` and `b`.
    pub(super) fn new(c: &PairContact, a: &Side, b: &Side, inv_h: f64) -> Self {
        let n = c.normal;
        let (ja, jb) = ((c.point_a - a.2).cross(n), (c.point_b - b.2).cross(n));
        let (wa, wb) = (a.1 * ja, b.1 * jb);
        let k = a.0 + b.0 + ja.dot(wa) + jb.dot(wb);
        Self { ja, jb, wa, wb, mass: if k > 0.0 { 1.0 / k } else { 0.0 }, bias: bias(c.dist, inv_h) }
    }

    /// One Gauss-Seidel update of the point's normal impulse `imp_n` on its sides' velocities `a` and `b`, the face's
    /// normal `n` and inverse masses `(ma, mb)`. Returns the square of the update's size as a speed: the impulse's
    /// change times the two sides' inverse masses.
    #[inline]
    pub(super) fn update(
        &self,
        n: DVec3,
        (ma, mb): (f64, f64),
        imp_n: &mut f64,
        a: &mut (DVec3, DVec3),
        b: &mut (DVec3, DVec3),
    ) -> f64 {
        let speed = n.dot(b.0 - a.0) + self.jb.dot(b.1) - self.ja.dot(a.1);
        let old = *imp_n;
        let new = (old + (self.bias - speed) * self.mass).max(0.0);
        let dn = new - old;
        *imp_n = new;
        a.0 -= n * (ma * dn);
        a.1 -= self.wa * dn;
        b.0 += n * (mb * dn);
        b.1 += self.wb * dn;
        let m = ma + mb;
        dn * dn * m * m
    }
}
