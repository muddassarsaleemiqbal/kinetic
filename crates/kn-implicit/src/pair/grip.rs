//! A face (a contact's points between the same two bodies with one normal) solved as two coupled units: its press, the
//! touching points' normal impulses moved together, and its grip, its friction, instead of a row at a time.
//!
//! The press: the touching points' normal speeds over a rigid face are a plane over it (a push and a tilt about each
//! tangent), so the press solves those three modes together, the points sharing each mode's impulse as a plane too
//! (a Galerkin step on the face's rigid modes, as `kn-constraint`'s coarse patch step, `lone/solve/coarse.rs`: Briggs,
//! Henson & McCormick, *A Multigrid Tutorial*, 2nd ed., SIAM 2000, ch. 3). It is taken only where no point would
//! pull; else, and for points not yet touching, the points are swept one by one (`pgs.rs`). A box resting flat
//! takes its weight on its four corners equally, which a point-by-point sweep leaves to chance.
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

use super::pgs::{self, Point, Row, Side};
use super::{PairContact, carrier_of};
use crate::body::Body;

/// A twist mode whose points' spread is below this (m²) is left out: the points are one point.
const SPREAD: f64 = 1e-10;
/// The flattest set of touching points pressed as one: their in-plane spread's determinant over its trace squared (a
/// square 0.25, points in a line 0).
const FLAT: f64 = 1e-3;

/// What a step's faces are built from: the bodies, each one's inverse mass and world inverse inertia (zero where it
/// does not move here), the inverse step and the zero slot of the static surfaces.
pub(super) struct Setup<'a> {
    pub(super) bodies: &'a [Body],
    pub(super) inv_m: &'a [(f64, DMat3)],
    pub(super) inv_h: f64,
    pub(super) fixed_slot: usize,
}

/// A face: its normal, its velocity slots and inverse masses, the three rows of its grip (force along `t1`, along
/// `t2`, twist about `n`), the inverse of their coupled effective-mass block, its friction coefficient, its points'
/// count and mean reach (to state a twist's change as a speed), and whether it twists.
#[derive(Clone, Copy, Debug)]
pub(super) struct Grip {
    n: DVec3,
    sa: usize,
    sb: usize,
    ma: f64,
    mb: f64,
    rows: [Row; 3],
    k_inv: DMat3,
    press: Option<Press>,
    friction: f64,
    points: f64,
    reach: f64,
    twists: bool,
}

/// A face's press: its touching points' normal impulses moved together as the face's three rigid normal modes (a push
/// and a tilt about each tangent), their rows, the inverse of their effective-mass block and their target speeds.
#[derive(Clone, Copy, Debug)]
struct Press {
    rows: [Row; 3],
    k_inv: DMat3,
    target: DVec3,
}

/// What a face's point carries of its grip and its press: the twist's direction at it (in `t1`, `t2`, per unit
/// twist), its distance from the face's centre, and its normal impulse per unit of each normal mode (zero for a point
/// not yet touching).
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Share {
    pub(super) twist: [f64; 2],
    pub(super) reach: f64,
    press: [f64; 3],
}

/// A face's points as the sweeps hold them: their normal rows, their shares of the grip and their impulses.
pub(super) struct Points<'a> {
    pub(super) rows: &'a mut Vec<Point>,
    pub(super) shares: &'a mut Vec<Share>,
    pub(super) imp: &'a mut Vec<[f64; 3]>,
}

impl Grip {
    /// The face `face` (its contacts, all between the same two bodies with one normal, tangents and friction): its
    /// points pushed to `out`, and its grip with the impulse its warm start carries. The warm start's tangent impulses
    /// are taken as the grip carries them; what it cannot carry (forces among the points that sum to nothing) is taken
    /// back off `vel`, where the warm start put it.
    pub(super) fn new(
        face: &[PairContact],
        s: &Setup<'_>,
        out: &mut Points<'_>,
        vel: &mut [(DVec3, DVec3)],
    ) -> Option<(Self, [f64; 3])> {
        let first = face.first()?;
        let k = f64::from(u32::try_from(face.len()).ok()?);
        let side = |i: usize| -> Side {
            let (m, ii) = s.inv_m.get(i).copied().unwrap_or((0.0, DMat3::ZERO));
            (m, ii, s.bodies.get(i).map_or(DVec3::ZERO, |b| b.x))
        };
        let ea = if first.body_a == usize::MAX { usize::MAX } else { carrier_of(s.bodies, first.body_a) };
        let eb = carrier_of(s.bodies, first.body_b);
        let a = if ea == usize::MAX { (0.0, DMat3::ZERO, DVec3::ZERO) } else { side(ea) };
        let b = side(eb);
        // Two sides on one carrier push nothing between them (pair contacts are only made between two carriers).
        let moves = a.0 + b.0 != 0.0 && ea != eb;
        let (ma, mb) = if moves { (a.0, b.0) } else { (0.0, 0.0) };
        let (n, t1, t2) = (first.normal, first.t1, first.t2);
        let centre = face.iter().fold(DVec3::ZERO, |sum, c| sum + c.point_b) / k;
        let offset = |c: &PairContact| {
            let d = c.point_b - centre;
            d - n * d.dot(n)
        };
        let spread = face.iter().map(|c| offset(c).length_squared()).sum::<f64>();
        let twists = spread > SPREAD;
        let mut rows = [Row::default(); 3];
        let start = out.imp.len();
        for c in face {
            let d = offset(c);
            let across = if twists { n.cross(d) / spread } else { DVec3::ZERO };
            out.shares.push(Share { twist: [across.dot(t1), across.dot(t2)], reach: d.length(), press: [0.0; 3] });
            out.rows.push(Point::new(c, &a, &b, s.inv_h));
            out.imp.push(c.impulse);
            let (ra, rb) = (c.point_a - a.2, c.point_b - b.2);
            for (row, dir) in rows.iter_mut().zip([t1 / k, t2 / k, across]) {
                row.d += dir;
                row.ja += ra.cross(dir);
                row.jb += rb.cross(dir);
            }
        }
        for row in &mut rows {
            row.wa = a.1 * row.ja;
            row.wb = b.1 * row.jb;
        }
        let entry = |i: &Row, j: &Row| (ma + mb) * i.d.dot(j.d) + i.ja.dot(j.wa) + i.jb.dot(j.wb);
        let [r0, r1, r2] = &rows;
        let k_full = DMat3::from_cols(
            DVec3::new(entry(r0, r0), entry(r1, r0), entry(r2, r0)),
            DVec3::new(entry(r0, r1), entry(r1, r1), entry(r2, r1)),
            DVec3::new(entry(r0, r2), entry(r1, r2), if twists { entry(r2, r2) } else { 1.0 }),
        );
        let reach = (spread / k).sqrt();
        let press = if moves { Press::new(face, &a, &b, s.inv_h, out.shares.get_mut(start..)) } else { None };
        let grip = Self {
            n,
            sa: if ea == usize::MAX { s.fixed_slot } else { ea },
            sb: eb,
            ma,
            mb,
            rows,
            k_inv: if moves { invert(&k_full).unwrap_or_else(|| diagonal(&k_full)) } else { DMat3::ZERO },
            press,
            friction: first.friction,
            points: k,
            reach: if reach > 0.0 { reach } else { 1.0 },
            twists,
        };
        let (Some(imp), Some(shares)) = (out.imp.get_mut(start..), out.shares.get(start..)) else { return None };
        let g = grip.gather(imp, shares);
        let (mut f, mut qa, mut qb) = (DVec3::ZERO, DVec3::ZERO, DVec3::ZERO);
        for ((c, i), sh) in face.iter().zip(imp.iter_mut()).zip(shares) {
            let (u1, u2) = grip.carried(g, sh);
            let dt = t1 * (u1 - i[1]) + t2 * (u2 - i[2]);
            *i = [i[0], u1, u2];
            f += dt;
            qa += (c.point_a - a.2).cross(dt);
            qb += (c.point_b - b.2).cross(dt);
        }
        if moves && f.length_squared() + qa.length_squared() + qb.length_squared() > 0.0 {
            if let Some(v) = vel.get_mut(grip.sa) {
                v.0 -= f * ma;
                v.1 -= a.1 * qa;
            }
            if let Some(v) = vel.get_mut(grip.sb) {
                v.0 += f * mb;
                v.1 += b.1 * qb;
            }
        }
        Some((grip, g))
    }

    /// The grip's impulse (force along `t1`, `t2` and twist) that the points' tangent impulses `imp` (their `[1]` and
    /// `[2]`) carry, with their shares: `f = Σ tᵢ`, `τ = Σ (n × dᵢ) · tᵢ`.
    fn gather(&self, imp: &[[f64; 3]], shares: &[Share]) -> [f64; 3] {
        let spread = self.reach * self.reach * self.points;
        let mut g = [0.0; 3];
        for (i, s) in imp.iter().zip(shares) {
            g[0] += i[1];
            g[1] += i[2];
            if self.twists {
                g[2] += (s.twist[0] * i[1] + s.twist[1] * i[2]) * spread;
            }
        }
        g
    }

    /// A point's tangent impulses carrying the grip's impulse `g`.
    fn carried(&self, g: [f64; 3], s: &Share) -> (f64, f64) {
        (g[0] / self.points + g[2] * s.twist[0], g[1] / self.points + g[2] * s.twist[1])
    }

    /// Each point's tangent impulses carrying the grip's impulse `g`.
    pub(super) fn spread_to(&self, g: [f64; 3], imp: &mut [[f64; 3]], shares: &[Share]) {
        for (i, s) in imp.iter_mut().zip(shares) {
            (i[1], i[2]) = self.carried(g, s);
        }
    }

    /// One Gauss-Seidel update of the face: its points' normal rows `points` (impulses `imp`, shares `shares`), then
    /// its grip `g` within the limit surface their normal impulses give, on the sweep's velocities. Returns the square
    /// of the largest change as a speed.
    #[inline]
    pub(super) fn sweep(
        &self,
        points: &[Point],
        shares: &[Share],
        imp: &mut [[f64; 3]],
        g: &mut [f64; 3],
        vel: &mut [(DVec3, DVec3)],
    ) -> f64 {
        if self.ma + self.mb == 0.0 {
            return 0.0;
        }
        let (Some(&a0), Some(&b0)) = (vel.get(self.sa), vel.get(self.sb)) else { return 0.0 };
        let (mut a, mut b) = (a0, b0);
        let (mut worst, mut load, mut moment) = (0.0_f64, 0.0, 0.0);
        let pressed = self.press.as_ref().and_then(|p| p.update(self, shares, imp, &mut a, &mut b));
        if let Some(w) = pressed {
            worst = w;
        }
        for ((p, i), s) in points.iter().zip(imp.iter_mut()).zip(shares) {
            // Pressed, a touching point's impulse is the press's; a point not yet touching is swept alone.
            if pressed.is_none() || s.press == [0.0; 3] {
                worst = worst.max(p.update(self.n, (self.ma, self.mb), &mut i[0], &mut a, &mut b));
            }
            load += i[0];
            moment += i[0] * s.reach;
        }
        worst = worst.max(self.update(g, load, moment, &mut a, &mut b));
        if let Some(v) = vel.get_mut(self.sa) {
            *v = a;
        }
        if let Some(v) = vel.get_mut(self.sb) {
            *v = b;
        }
        worst
    }

    /// One update of the grip's impulse `g`, its points carrying normal impulse `load` and `moment` (`Σ λₙᵢ |dᵢ|`).
    fn update(&self, g: &mut [f64; 3], load: f64, moment: f64, a: &mut (DVec3, DVec3), b: &mut (DVec3, DVec3)) -> f64 {
        let [r0, r1, r2] = &self.rows;
        let v = DVec3::new(r0.speed(a, b), r1.speed(a, b), if self.twists { r2.speed(a, b) } else { 0.0 });
        let step = self.k_inv * v;
        let (mut f1, mut f2, mut tw) = (g[0] - step.x, g[1] - step.y, if self.twists { g[2] - step.z } else { 0.0 });
        let (fmax, tmax) = (self.friction * load, self.friction * moment);
        if fmax <= 0.0 {
            (f1, f2, tw) = (0.0, 0.0, 0.0);
        } else {
            if tmax <= 0.0 {
                tw = 0.0;
            }
            let q = (f1 * f1 + f2 * f2) / (fmax * fmax) + if tmax > 0.0 { tw * tw / (tmax * tmax) } else { 0.0 };
            if q > 1.0 {
                let s = 1.0 / q.sqrt();
                (f1, f2, tw) = (f1 * s, f2 * s, tw * s);
            }
        }
        let d = [f1 - g[0], f2 - g[1], tw - g[2]];
        *g = [f1, f2, tw];
        let lin = r0.d * d[0] + r1.d * d[1] + r2.d * d[2];
        a.0 -= lin * self.ma;
        a.1 -= r0.wa * d[0] + r1.wa * d[1] + r2.wa * d[2];
        b.0 += lin * self.mb;
        b.1 += r0.wb * d[0] + r1.wb * d[1] + r2.wb * d[2];
        let m = (self.ma + self.mb) / self.points;
        let t = d[2] / self.reach;
        (d[0] * d[0] + d[1] * d[1] + t * t) * m * m
    }
}

/// The smallest determinant of a 3 × 3 effective-mass block, as a share of its diagonal's product (at most 1 for a
/// positive-definite block, Hadamard's inequality), that is inverted: below it the block is nearly singular and its
/// inverse would turn a speed's rounding into an impulse without bound.
const CONDITION: f64 = 1e-9;

/// `k`'s inverse if it is positive definite and not nearly singular.
fn invert(k: &DMat3) -> Option<DMat3> {
    let diag = k.x_axis.x * k.y_axis.y * k.z_axis.z;
    let det = k.determinant();
    (k.x_axis.x > 0.0 && k.y_axis.y > 0.0 && diag.is_finite() && det.is_finite() && det > CONDITION * diag)
        .then(|| k.inverse())
}

/// A third of the inverse of `k`'s diagonal, zero where an entry is not positive: a damped Jacobi step on the block,
/// which cannot overshoot (`D⁻¹ K` of a positive semi-definite 3 × 3 block has no eigenvalue above 3).
fn diagonal(k: &DMat3) -> DMat3 {
    let inv = |x: f64| if x > 0.0 && x.is_finite() { 1.0 / (3.0 * x) } else { 0.0 };
    DMat3::from_diagonal(DVec3::new(inv(k.x_axis.x), inv(k.y_axis.y), inv(k.z_axis.z)))
}

impl Press {
    /// The press of `face`'s touching points (those at or past contact) on sides `a` and `b`, their shares written to
    /// `shares`; `None` where fewer than three touch or they lie nearly in a line.
    fn new(face: &[PairContact], a: &Side, b: &Side, inv_h: f64, shares: Option<&mut [Share]>) -> Option<Self> {
        let shares = shares?;
        let touching = || face.iter().filter(|c| c.dist <= 0.0);
        let k = f64::from(u32::try_from(touching().count()).ok()?);
        let first = face.first()?;
        let (n, t1, t2) = (first.normal, first.t1, first.t2);
        if k < 3.0 {
            return None;
        }
        let centre = touching().fold(DVec3::ZERO, |sum, c| sum + c.point_b) / k;
        let flat = |c: &PairContact| ((c.point_b - centre).dot(t1), (c.point_b - centre).dot(t2));
        let (suu, suv, svv) =
            touching().map(flat).fold((0.0, 0.0, 0.0), |(x, y, z), (u, v)| (x + u * u, y + u * v, z + v * v));
        let trace = suu + svv;
        if trace <= 0.0 || suu * svv - suv * suv <= FLAT * trace * trace {
            return None;
        }
        let inv_l = (k / trace).sqrt();
        let mut rows = [Row::default(); 3];
        let mut target = DVec3::ZERO;
        for (c, s) in face.iter().zip(shares.iter_mut()) {
            if c.dist > 0.0 {
                continue;
            }
            let (u, v) = flat(c);
            s.press = [1.0 / k, u * inv_l / k, v * inv_l / k];
            let bias = pgs::bias(c.dist, inv_h);
            target += DVec3::from_array(s.press) * bias;
            let (ja, jb) = ((c.point_a - a.2).cross(n), (c.point_b - b.2).cross(n));
            for (row, &w) in rows.iter_mut().zip(&s.press) {
                row.d += n * w;
                row.ja += ja * w;
                row.jb += jb * w;
            }
        }
        for row in &mut rows {
            row.wa = a.1 * row.ja;
            row.wb = b.1 * row.jb;
        }
        let entry = |i: &Row, j: &Row| (a.0 + b.0) * i.d.dot(j.d) + i.ja.dot(j.wa) + i.jb.dot(j.wb);
        let [r0, r1, r2] = &rows;
        let k_full = DMat3::from_cols(
            DVec3::new(entry(r0, r0), entry(r1, r0), entry(r2, r0)),
            DVec3::new(entry(r0, r1), entry(r1, r1), entry(r2, r1)),
            DVec3::new(entry(r0, r2), entry(r1, r2), entry(r2, r2)),
        );
        let Some(k_inv) = invert(&k_full) else {
            for s in shares.iter_mut() {
                s.press = [0.0; 3];
            }
            return None;
        };
        Some(Self { rows, k_inv, target })
    }

    /// Moves the touching points' normal impulses `imp` together to the press's targets, if none would pull; returns
    /// the square of the largest change as a speed, or `None` (nothing changed) if one would.
    fn update(
        &self,
        face: &Grip,
        shares: &[Share],
        imp: &mut [[f64; 3]],
        a: &mut (DVec3, DVec3),
        b: &mut (DVec3, DVec3),
    ) -> Option<f64> {
        let [r0, r1, r2] = &self.rows;
        let x = self.k_inv * (self.target - DVec3::new(r0.speed(a, b), r1.speed(a, b), r2.speed(a, b)));
        let x = x.to_array();
        let change = |s: &Share| s.press[0] * x[0] + s.press[1] * x[1] + s.press[2] * x[2];
        if imp.iter().zip(shares).any(|(i, s)| i[0] + change(s) < 0.0) {
            return None;
        }
        let mut worst = 0.0_f64;
        for (i, s) in imp.iter_mut().zip(shares) {
            let dn = change(s);
            i[0] += dn;
            worst = worst.max(dn * dn);
        }
        let lin = r0.d * x[0] + r1.d * x[1] + r2.d * x[2];
        a.0 -= lin * face.ma;
        a.1 -= r0.wa * x[0] + r1.wa * x[1] + r2.wa * x[2];
        b.0 += lin * face.mb;
        b.1 += r0.wb * x[0] + r1.wb * x[1] + r2.wb * x[2];
        let m = face.ma + face.mb;
        Some(worst * m * m)
    }
}

#[cfg(test)]
mod tests;
