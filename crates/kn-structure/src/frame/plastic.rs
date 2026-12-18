//! A plastic hinge inside a frame (`damage-wear-structure.md` §3.4, STR-12): the hinge is a turn `θ_p` imposed at
//! one end of one beam, about one of its axes. The frame's answer to it is one more load case on the same factors,
//! the beam's own stiffness times the imposed turn put at its nodes (an initial strain's equivalent loads; McGuire,
//! Gallagher and Ziemian, *Matrix Structural Analysis*, 2nd ed. 2000, §6.6), so the moment it takes off that end, `S`
//! per radian, costs one back-solve and no new factorisation: the rank-one (Sherman–Morrison–Woodbury) update of a
//! released degree of freedom, read through the influence it has. With the hinge's own hardening `H`, the moment
//! at that end falls to `M_p + H θ_p` when
//!
//! ```text
//! θ_p = (M_e − M_p) / (S + H)
//! ```
//!
//! `M_e` the elastic moment there (Neal, *The Plastic Methods of Structural Analysis*, 3rd ed. 1977, ch. 4's
//! step-by-step method, one hinge at a time).

use kn_math::DVec3;

use super::{Element, Frame, Load, Scratch};
use crate::Hinge;

/// Which end of a beam.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum End {
    /// Its first node's.
    A,
    /// Its second node's.
    B,
}

/// A hinge formed at one end of one beam.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Yielded {
    /// Its plastic turn, rad.
    pub turn: f64,
    /// The moment it then carries, N·m.
    pub moment: f64,
    /// The elastic moment it was loaded to, N·m.
    pub elastic: f64,
    /// The moment one radian of turn takes off it, `S`, N·m/rad.
    pub stiffness: f64,
}

impl Element {
    /// The loads at the ends `(a, b)`, local axes, from the ends' displacements and rotations in the group's frame.
    fn ends(&self, (ua, ta): (DVec3, DVec3), (ub, tb): (DVec3, DVec3)) -> [(DVec3, DVec3); 2] {
        let turn = self.rotation.transpose();
        let (ua, ta, ub, tb) = (turn * ua, turn * ta, turn * ub, turn * tb);
        let at = |own: [[kn_math::DMat3; 2]; 2], other: [[kn_math::DMat3; 2]; 2], (u, t): (DVec3, DVec3), (v, s)| {
            let [[ff, fm], [mf, mm]] = own;
            let [[gf, gm], [nf, nm]] = other;
            (ff * u + fm * t + gf * v + gm * s, mf * u + mm * t + nf * v + nm * s)
        };
        [at(self.aa, self.ab, (ua, ta), (ub, tb)), at(self.bb, self.ba, (ub, tb), (ua, ta))]
    }

    /// The nodal loads, group frame, of a unit turn imposed at `end` about the beam's own `axis`: `(node, force,
    /// moment)` for each end.
    fn imposed(&self, end: End, axis: DVec3) -> [(usize, DVec3, DVec3); 2] {
        let r = self.rotation;
        let (near, far, at, other) = match end {
            End::A => (self.aa, self.ba, self.a, self.b),
            End::B => (self.bb, self.ab, self.b, self.a),
        };
        let [[_, nf], [_, nm]] = near;
        let [[_, ff], [_, fm]] = far;
        [(at, r * (nf * axis), r * (nm * axis)), (other, r * (ff * axis), r * (fm * axis))]
    }
}

impl Frame {
    /// The moment about the beam's own `axis` at `end` of beam `beam` under `loads`, and with a unit turn imposed
    /// there: `(M_e, S)`. Two back-solves on the frame's factors.
    fn hinge_moments(&self, loads: &[Load], beam: usize, end: End, axis: DVec3) -> Option<(f64, f64)> {
        let e = self.elements.get(beam)?;
        let side = usize::from(end == End::B);
        let read = |motion: &[(DVec3, DVec3)]| {
            let at = |n: usize| motion.get(n).copied().unwrap_or((DVec3::ZERO, DVec3::ZERO));
            e.ends(at(e.a), at(e.b)).get(side).map_or(0.0, |&(_, m)| m.dot(axis))
        };
        let unit: Vec<Load> =
            e.imposed(end, axis).iter().map(|&(node, force, moment)| Load { node, force, moment }).collect();
        let solved = self.displacements(&[loads.to_vec(), unit], &mut Scratch::default())?;
        let (elastic, after) = (read(solved.first()?), read(solved.get(1)?));
        // The beam's end moment is its stiffness on the motion less the imposed turn: `(K_e (u − d))`.
        let [[_, _], [_, own]] = match end {
            End::A => e.aa,
            End::B => e.bb,
        };
        Some((elastic, (own * axis).dot(axis) - after))
    }

    /// The hinge `hinge` formed at `end` of beam `beam`, bending about the beam's own `axis`, under `loads`: its
    /// plastic turn and the moment it then carries, from the elastic moment and the frame's `S` (two back-solves).
    /// `None` if there is no such beam or the moment stays inside `M_p`.
    #[must_use]
    pub fn yield_hinge(
        &self,
        loads: &[Load],
        (beam, end, axis): (usize, End, DVec3),
        hinge: &Hinge,
    ) -> Option<Yielded> {
        let (elastic, stiffness) = self.hinge_moments(loads, beam, end, axis)?;
        let mp = hinge.plastic_moment.value();
        let excess = elastic.abs() - mp;
        if excess <= 0.0 {
            return None;
        }
        let r = hinge.hardening.clamp(0.0, 0.999_999);
        let h = hinge.stiffness.value() * r / (1.0 - r);
        let turn = elastic.signum() * excess / (stiffness + h);
        Some(Yielded { turn, moment: elastic - stiffness * turn, elastic, stiffness })
    }
}

#[cfg(test)]
mod tests;
