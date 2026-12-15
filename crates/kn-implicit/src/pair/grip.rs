//! A face's friction solved as one coupled unit at the face, its grip, instead of two tangent rows at every point.
//!
//! Between two rigid bodies, the tangent impulses at a face's points move the bodies only through their sum (a force
//! in the face's plane) and their twist about the normal: three modes, whatever the number of points. The grip's three
//! rows are the points' tangent rows restricted to those modes (a force shared equally by the points, `f / k`, and a
//! twist `τ` carried by each point across its offset `dᵢ` from the points' centre, `τ (n × dᵢ) / Σ|dᵢ|²`), so a
//! sweep solves the face's friction with one coupled 3 × 3 update instead of `2k` coupled point rows, and the impulses
//! stored on the points afterwards have exactly the force and twist the grip applied.
//!
//! The friction bound is the face's, not each point's: a rigid face sliding with dry friction carries a force and a
//! twist inside its limit surface (Goyal, Ruina & Papadopoulos, "Planar sliding with dry friction. Part 1. Limit
//! surface and moment function", *Wear* 143, 1991), taken as the ellipsoid `|f|² / (μ N)² + τ² / (μ M)² ≤ 1` (Howe &
//! Cutkosky, "Practical force-motion models for sliding manipulation", *IJRR* 15(6), 1996), with `N = Σ λₙᵢ` the
//! face's normal impulse and `M = Σ λₙᵢ |dᵢ|` the most twist its points' friction can hold. A single point has no
//! twist: its grip is its own Coulomb disk, as before.

use kn_math::{DMat3, DVec3};

use super::pgs::Row;
use super::{PairContact, carrier_of};
use crate::body::Body;

/// A twist mode whose points' spread is below this (m²) is left out: the points are one point.
const SPREAD: f64 = 1e-10;

/// A face's grip: its velocity slots and inverse masses, the three rows (force along `t1`, along `t2`, twist about
/// `n`), the inverse of their coupled effective-mass block, its friction coefficient and its points' count and mean
/// reach (to state a twist's change as a speed).
#[derive(Clone, Copy, Debug)]
pub(super) struct Grip {
    sa: usize,
    sb: usize,
    ma: f64,
    mb: f64,
    rows: [Row; 3],
    k_inv: DMat3,
    friction: f64,
    points: f64,
    reach: f64,
    twists: bool,
}

/// What a face's points carry of its grip: their share of the force (`1/k`), the twist's direction at each (in `t1`,
/// `t2`) and each point's distance from the centre.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Share {
    pub(super) twist: [f64; 2],
    pub(super) reach: f64,
}

impl Grip {
    /// The grip of `face` (its contacts, all between the same two bodies with one normal, tangents and friction),
    /// with each point's share pushed to `shares`. `inv_m` and `fixed_slot` are as `pgs::prep`'s.
    pub(super) fn new(
        face: &[PairContact],
        bodies: &[Body],
        inv_m: &[(f64, DMat3)],
        fixed_slot: usize,
        shares: &mut Vec<Share>,
    ) -> Option<Self> {
        let first = face.first()?;
        let k = f64::from(u32::try_from(face.len()).ok()?);
        let side = |i: usize| -> (f64, DMat3, DVec3) {
            let (m, ii) = inv_m.get(i).copied().unwrap_or((0.0, DMat3::ZERO));
            (m, ii, bodies.get(i).map_or(DVec3::ZERO, |b| b.x))
        };
        let ea = if first.body_a == usize::MAX { usize::MAX } else { carrier_of(bodies, first.body_a) };
        let eb = carrier_of(bodies, first.body_b);
        let (ma, ia, xa) = if ea == usize::MAX { (0.0, DMat3::ZERO, DVec3::ZERO) } else { side(ea) };
        let (mb, ib, xb) = side(eb);
        let (n, t1, t2) = (first.normal, first.t1, first.t2);
        let centre = face.iter().fold(DVec3::ZERO, |s, c| s + c.point_b) / k;
        let offset = |c: &PairContact| {
            let d = c.point_b - centre;
            d - n * d.dot(n)
        };
        let spread = face.iter().map(|c| offset(c).length_squared()).sum::<f64>();
        let twists = spread > SPREAD;
        let mut rows = [Row::default(); 3];
        for c in face {
            let d = offset(c);
            let across = if twists { n.cross(d) / spread } else { DVec3::ZERO };
            shares.push(Share { twist: [across.dot(t1), across.dot(t2)], reach: d.length() });
            let (ra, rb) = (c.point_a - xa, c.point_b - xb);
            for (row, dir) in rows.iter_mut().zip([t1 / k, t2 / k, across]) {
                row.d += dir;
                row.ja += ra.cross(dir);
                row.jb += rb.cross(dir);
            }
        }
        for row in &mut rows {
            row.wa = ia * row.ja;
            row.wb = ib * row.jb;
        }
        let entry = |i: &Row, j: &Row| (ma + mb) * i.d.dot(j.d) + i.ja.dot(j.wa) + i.jb.dot(j.wb);
        let [r0, r1, r2] = &rows;
        let k_full = DMat3::from_cols(
            DVec3::new(entry(r0, r0), entry(r1, r0), entry(r2, r0)),
            DVec3::new(entry(r0, r1), entry(r1, r1), entry(r2, r1)),
            DVec3::new(entry(r0, r2), entry(r1, r2), if twists { entry(r2, r2) } else { 1.0 }),
        );
        let det = k_full.determinant();
        let k_inv = if det > 0.0 && det.is_finite() { k_full.inverse() } else { DMat3::ZERO };
        let reach = (spread / k).sqrt();
        Some(Self {
            sa: if ea == usize::MAX { fixed_slot } else { ea },
            sb: eb,
            ma,
            mb,
            rows,
            k_inv,
            friction: first.friction,
            points: k,
            reach: if reach > 0.0 { reach } else { 1.0 },
            twists,
        })
    }

    /// The grip's impulse (force along `t1`, `t2` and twist) that the points' tangent impulses `imp` (their `[1]` and
    /// `[2]`) carry, with their shares.
    pub(super) fn gather(&self, imp: &[[f64; 3]], shares: &[Share]) -> [f64; 3] {
        let mut g = [0.0; 3];
        for (i, s) in imp.iter().zip(shares) {
            g[0] += i[1];
            g[1] += i[2];
            if self.twists {
                // `τ = Σ (n × dᵢ) · tᵢ`, and each share is `(n × dᵢ) / Σ|dᵢ|²`.
                g[2] += (s.twist[0] * i[1] + s.twist[1] * i[2]) * self.spread();
            }
        }
        g
    }

    /// Each point's tangent impulses carrying the grip's impulse `g`.
    pub(super) fn spread_to(&self, g: [f64; 3], imp: &mut [[f64; 3]], shares: &[Share]) {
        for (i, s) in imp.iter_mut().zip(shares) {
            i[1] = g[0] / self.points + g[2] * s.twist[0];
            i[2] = g[1] / self.points + g[2] * s.twist[1];
        }
    }

    /// `Σ|dᵢ|²`, from the twist shares' scale (a share is `|dᵢ| / Σ|dᵢ|²` long).
    fn spread(&self) -> f64 {
        self.reach * self.reach * self.points
    }

    /// One update of the grip's impulse `g`, its face's points carrying normal impulse `load` and the most twist
    /// `μ`-free `moment` (`Σ λₙᵢ |dᵢ|`). Returns the square of the update's size as a speed.
    pub(super) fn solve(&self, g: &mut [f64; 3], load: f64, moment: f64, vel: &mut [(DVec3, DVec3)]) -> f64 {
        let (Some(&a), Some(&b)) = (vel.get(self.sa), vel.get(self.sb)) else { return 0.0 };
        if self.ma + self.mb == 0.0 || self.sa == self.sb {
            return 0.0;
        }
        let [r0, r1, r2] = &self.rows;
        let v = DVec3::new(r0.speed(&a, &b), r1.speed(&a, &b), if self.twists { r2.speed(&a, &b) } else { 0.0 });
        let step = self.k_inv * v;
        let (mut f1, mut f2, mut tw) = (g[0] - step.x, g[1] - step.y, if self.twists { g[2] - step.z } else { 0.0 });
        let fmax = self.friction * load;
        let tmax = self.friction * moment;
        if fmax <= 0.0 {
            (f1, f2, tw) = (0.0, 0.0, 0.0);
        } else {
            let q = (f1 * f1 + f2 * f2) / (fmax * fmax) + if tmax > 0.0 { tw * tw / (tmax * tmax) } else { 0.0 };
            if tmax <= 0.0 {
                tw = 0.0;
            }
            if q > 1.0 {
                let s = 1.0 / q.sqrt();
                (f1, f2, tw) = (f1 * s, f2 * s, tw * s);
            }
        }
        let d = [f1 - g[0], f2 - g[1], tw - g[2]];
        *g = [f1, f2, tw];
        if d == [0.0; 3] {
            return 0.0;
        }
        let lin = r0.d * d[0] + r1.d * d[1] + r2.d * d[2];
        if let Some(s) = vel.get_mut(self.sa) {
            s.0 -= lin * self.ma;
            s.1 -= r0.wa * d[0] + r1.wa * d[1] + r2.wa * d[2];
        }
        if let Some(s) = vel.get_mut(self.sb) {
            s.0 += lin * self.mb;
            s.1 += r0.wb * d[0] + r1.wb * d[1] + r2.wb * d[2];
        }
        let m = (self.ma + self.mb) / self.points;
        let t = d[2] / self.reach;
        (d[0] * d[0] + d[1] * d[1] + t * t) * m * m
    }
}
