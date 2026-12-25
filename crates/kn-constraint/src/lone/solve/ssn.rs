//! Coupled per-lane Alart–Curnier semi-smooth Newton / Levenberg–Marquardt solver, for either pass ([`Targets`]).
//!
//! When a patch has a sliding point or a lifting corner, the 6×6 sticking solve (`coupled.rs`) rejects the step and
//! the split normal/friction sweep ping-pongs through off-diagonal normal–tangent coupling `K_{nt}` (especially on
//! slender welded arms, where `|K_{nt}| / √(K_{nn} K_{tt})` approaches 0.9) and across multi-point Coulomb disks.
//!
//! For each lane not yet settled, this module solves all `m ∈ [1, 8]` points simultaneously via the exact
//! Alart–Curnier complementarity map `F(λ) = 0`:
//! - Separating points (`a_n ≤ 0`) are condensed out in closed form (`Δλ = −λ`) on every iteration, so a 4- or
//!   8-point box/compound manifold with 1 or 2 active corners solves only a 3×3 or 6×6 linear system.
//! - Multi-point coplanar rigid patches have a rank-deficient Delassus matrix (`rank ≤ 6` for `m ≥ 3`), so a raw
//!   `(J + ε I) Δλ = −F` solve can explode along `ker(J)` by `O(1/ε)`. Solving the Levenberg–Marquardt normal
//!   equations `(Jᵀ J + μ_lm I) Δλ = −Jᵀ F` via Cholesky `L Lᵀ` guarantees `Jᵀ F ⊥ ker(J)` (zero nullspace blow-up),
//!   strict descent on `Φ(λ) = ½ ‖F(λ)‖²`, and local quadratic convergence (Yamashita & Fukushima, *Computing* 2001).
//!
//! Strictly lane-independent: each lane reads and writes only its own scalar data, and a lane's result is accepted
//! only when the projected feasible impulse satisfies every normal and Coulomb velocity residual to `< ½ SETTLED`.

use kn_math::{DMat3, DVec3};

use super::{Ends, SETTLED, speculative};
use crate::lone::bundle::Point;
use crate::lone::wide::{LANES, Mask, WSym, WVec, Wide};
use crate::solve::Soft;

mod dense;

use dense::{solve_3x3, solve_lm};

/// Maximum Newton/LM iterations per lane.
const MAX_ITERS: usize = 12;

/// Scalar rigid-body inverse inertia matrix extracted from a single SIMD lane.
#[inline(always)]
fn sym_lane(s: &WSym, lane: usize) -> DMat3 {
    let g = |w: Wide| w.lane(lane);
    DMat3::from_cols(
        DVec3::new(g(s.xx), g(s.xy), g(s.xz)),
        DVec3::new(g(s.xy), g(s.yy), g(s.yz)),
        DVec3::new(g(s.xz), g(s.yz), g(s.zz)),
    )
}

/// Scalar 3-vector extracted from a single SIMD lane.
#[inline(always)]
fn vec_lane(v: &WVec, lane: usize) -> DVec3 {
    DVec3::new(v.x.lane(lane), v.y.lane(lane), v.z.lane(lane))
}

/// Writes a scalar `f64` into lane `lane` of a `Wide`.
#[inline(always)]
fn set_lane(w: &mut Wide, lane: usize, val: f64) {
    let mut a = w.lanes();
    if let Some(slot) = a.get_mut(lane) {
        *slot = val;
    }
    *w = Wide::new(a);
}

/// Adds a scalar `DVec3` into lane `lane` of a `WVec`.
#[inline(always)]
fn add_vec_lane(v: &mut WVec, lane: usize, d: DVec3) {
    let (nx, ny, nz) = (v.x.lane(lane) + d.x, v.y.lane(lane) + d.y, v.z.lane(lane) + d.z);
    set_lane(&mut v.x, lane, nx);
    set_lane(&mut v.y, lane, ny);
    set_lane(&mut v.z, lane, nz);
}

/// Axis `c` unit vector in the contact frame (`0 = normal, 1 = t1, 2 = t2`).
#[inline(always)]
const fn frame_axis(c: usize) -> DVec3 {
    match c {
        0 => DVec3::X,
        1 => DVec3::Y,
        _ => DVec3::Z,
    }
}

/// What each point's rows are solved to in a pass.
pub(super) struct Targets<const N: usize> {
    /// The speeds added to its closing velocity along the frame's axes: a gap's, an overlap's push out, the free motion's drift.
    offset: [[Wide; 3]; N],
    /// How much its normal gives, m/s for each N·s: nothing where it is rigid.
    give: [Wide; N],
}

impl<const N: usize> Targets<N> {
    /// The pass's own, as its sweeps have them ([`speculative`]): `fold` one over the substep `h` where the drift is folded in.
    #[inline(always)]
    pub(super) fn new<const BIAS: bool>(
        points: &[Point; N],
        separations: &[Wide; N],
        used: usize,
        (h, fold, soft): (f64, Wide, Soft),
    ) -> Self {
        let mut out = Self { offset: [[Wide::ZERO; 3]; N], give: [Wide::ZERO; N] };
        let rows = out.offset.iter_mut().zip(&mut out.give).zip(points).zip(separations).take(used);
        for (((offset, give), q), &s) in rows {
            let (bias_v, mass_scale, impulse_scale) = speculative(s, h, BIAS, soft);
            let [drift, drift1, drift2] = q.drift;
            *offset = [drift * fold + bias_v, drift1 * fold, drift2 * fold];
            // Where a sweep leaves a pushing row alone, `m s (v + b) + i λ = 0`: it gives `i / (m s)`.
            let mass = Wide::select(q.mass.ne(Wide::ZERO), q.mass, Wide::splat(1.0));
            *give = impulse_scale.over(mass * mass_scale);
        }
        out
    }
}

/// Per-lane contact system: `m ≤ P` points (`dim = 3 m ≤ D`), Delassus matrix `k`, free velocity `u`, diagonal scales
/// `(rn, rt)`, friction coefficient `mu`, and the angular responses needed to push the accepted `Δλ` back into `e`.
struct LaneProblem<const P: usize, const D: usize> {
    m: usize,
    dim: usize,
    mu: f64,
    ims: f64,
    k: [[f64; D]; D],
    u: [f64; D],
    lam0: [f64; D],
    rn: [f64; P],
    rt: [f64; P],
    ia_r: [DVec3; D],
    ib_r: [DVec3; D],
}

impl<const P: usize, const D: usize> LaneProblem<P, D> {
    /// Extracts the `m`-point coupled Delassus system for `lane`. Returns `None` if `m` is outside `1..=P` or any
    /// normal/tangent diagonal is degenerate.
    fn extract<const N: usize>(
        e: &Ends,
        points: &[Point; N],
        has: &[Mask; N],
        targets: &Targets<N>,
        used: usize,
        (friction, inv_inertia, lane): (Wide, &[WSym; 2], usize),
    ) -> Option<(Self, [usize; P])> {
        let mut idx = [0_usize; P];
        let mut m = 0_usize;
        for (k_pt, (q, &on)) in points.iter().zip(has).enumerate().take(used) {
            if !on.lane(lane) || q.mass.lane(lane) == 0.0 {
                continue;
            }
            if m >= P {
                return None;
            }
            if let Some(slot) = idx.get_mut(m) {
                *slot = k_pt;
            }
            m += 1;
        }
        if m == 0 {
            return None;
        }
        let dim = m * 3;
        let ims = e.ims.lane(lane);
        let mu = friction.lane(lane).max(0.0);
        let [ka, kb] = inv_inertia;
        let (ia, ib) = (sym_lane(ka, lane), sym_lane(kb, lane));
        let (u_vel, wa, wb) = (vec_lane(&e.u, lane), vec_lane(&e.wa, lane), vec_lane(&e.wb, lane));

        let mut a_arm = [DVec3::ZERO; D];
        let mut b_arm = [DVec3::ZERO; D];
        let mut ia_r = [DVec3::ZERO; D];
        let mut ib_r = [DVec3::ZERO; D];
        let mut v0 = [0.0; D];
        let mut lam0 = [0.0; D];

        for p in 0..m {
            let pt_idx = idx.get(p).copied()?;
            let q = points.get(pt_idx)?;
            let [on, o1, o2] = targets.offset.get(pt_idx)?.map(|o| o.lane(lane));
            let (ra, rb) = (vec_lane(&q.ra, lane), vec_lane(&q.rb, lane));
            for c in 0..3 {
                let row = p * 3 + c;
                let ax = frame_axis(c);
                let (aa, bb) = (ra.cross(ax), rb.cross(ax));
                let (ira, irb) = (ia * aa, ib * bb);
                let v_lin = match c {
                    0 => u_vel.x + on,
                    1 => u_vel.y + o1,
                    _ => u_vel.z + o2,
                };
                if let Some(s) = a_arm.get_mut(row) {
                    *s = aa;
                }
                if let Some(s) = b_arm.get_mut(row) {
                    *s = bb;
                }
                if let Some(s) = ia_r.get_mut(row) {
                    *s = ira;
                }
                if let Some(s) = ib_r.get_mut(row) {
                    *s = irb;
                }
                if let Some(s) = v0.get_mut(row) {
                    *s = v_lin + wb.dot(bb) - wa.dot(aa);
                }
                if let (Some(s), Some(l)) = (lam0.get_mut(row), q.lambda.get(c)) {
                    *s = l.lane(lane);
                }
            }
        }

        let mut k = [[0.0; D]; D];
        let mut u = [0.0; D];
        build_delassus(dim, ims, (&a_arm, &b_arm, &ia_r, &ib_r), (&v0, &lam0), (&mut k, &mut u));

        // A soft normal gives with its impulse, beside what the bodies do.
        for (p, &pt_idx) in idx.iter().enumerate().take(m) {
            if let (Some(slot), Some(give)) =
                (k.get_mut(p * 3).and_then(|row| row.get_mut(p * 3)), targets.give.get(pt_idx))
            {
                *slot += give.lane(lane);
            }
        }

        let mut rn = [0.0; P];
        let mut rt = [0.0; P];
        for p in 0..m {
            let knn = k.get(p * 3).and_then(|r| r.get(p * 3)).copied().unwrap_or(0.0);
            let k11 = k.get(p * 3 + 1).and_then(|r| r.get(p * 3 + 1)).copied().unwrap_or(0.0);
            let k22 = k.get(p * 3 + 2).and_then(|r| r.get(p * 3 + 2)).copied().unwrap_or(0.0);
            let ktt = 0.5 * (k11 + k22);
            if knn <= 1e-18 || ktt <= 1e-18 {
                return None;
            }
            if let (Some(sn), Some(st)) = (rn.get_mut(p), rt.get_mut(p)) {
                *sn = 1.0 / knn;
                *st = 1.0 / ktt;
            }
        }

        Some((Self { m, dim, mu, ims, k, u, lam0, rn, rt, ia_r, ib_r }, idx))
    }

    /// Evaluates `v = u + K λ`, the Alart–Curnier residual `f`, merit `½ ‖f‖²`, and worst velocity residual (m/s).
    fn eval(&self, lam: &[f64; D], v: &mut [f64; D], f: &mut [f64; D]) -> (f64, f64) {
        for (dst, &src) in v.iter_mut().zip(&self.u).take(self.dim) {
            *dst = src;
        }
        // `K` is symmetric: accumulate column `c` only when `lam[c] != 0` (skips all separating points in O(1)).
        for (c, &lc) in lam.iter().enumerate().take(self.dim) {
            if lc == 0.0 {
                continue;
            }
            if let Some(col) = self.k.get(c) {
                for (vr, &kcr) in v.iter_mut().zip(col).take(self.dim) {
                    *vr += kcr * lc;
                }
            }
        }
        let mut phi = 0.0;
        let mut err_v = 0.0_f64;
        for p in 0..self.m {
            let (i0, i1, i2) = (p * 3, p * 3 + 1, p * 3 + 2);
            let ln = lam.get(i0).copied().unwrap_or(0.0);
            let t1 = lam.get(i1).copied().unwrap_or(0.0);
            let t2 = lam.get(i2).copied().unwrap_or(0.0);
            let vn = v.get(i0).copied().unwrap_or(0.0);
            let v1 = v.get(i1).copied().unwrap_or(0.0);
            let v2 = v.get(i2).copied().unwrap_or(0.0);
            let rn = self.rn.get(p).copied().unwrap_or(1.0);
            let rt = self.rt.get(p).copied().unwrap_or(1.0);

            let an = ln - rn * vn;
            let (fn_val, ft1, ft2) = if an <= 0.0 {
                (ln, t1, t2)
            } else {
                let rad = self.mu * an;
                let (z1, z2) = (t1 - rt * v1, t2 - rt * v2);
                let zn = kn_math::det::sqrt(z1 * z1 + z2 * z2);
                if rad <= 0.0 {
                    (rn * vn, t1, t2)
                } else if zn <= rad {
                    (rn * vn, rt * v1, rt * v2)
                } else {
                    let s = rad / zn;
                    (rn * vn, t1 - s * z1, t2 - s * z2)
                }
            };
            if let Some(s) = f.get_mut(i0) {
                *s = fn_val;
            }
            if let Some(s) = f.get_mut(i1) {
                *s = ft1;
            }
            if let Some(s) = f.get_mut(i2) {
                *s = ft2;
            }
            phi += 0.5 * (fn_val * fn_val + ft1 * ft1 + ft2 * ft2);
            err_v = err_v.max(fn_val.abs() / rn).max(kn_math::det::sqrt(ft1 * ft1 + ft2 * ft2) / rt);
        }
        (phi, err_v)
    }

    /// Condenses separating points (`a_n ≤ 0`, where `Δλ = −λ`) and solves the reduced system over the active points:
    /// direct 3×3 solve for 1 active point, or SPD Levenberg–Marquardt `(Jᵀ J + lm I) Δλ = −Jᵀ F` via Cholesky for
    /// 2+ active points so coplanar rigid nullspaces never blow up.
    fn newton_step(&self, lam: &[f64; D], v: &[f64; D], f: &[f64; D], lm: f64) -> Option<[f64; D]> {
        let mut act = [0_usize; P];
        let mut n_act = 0_usize;
        let mut dlam = [0.0; D];
        let mut has_sep_nz = false;
        let mut sep_delta = [0.0; D];

        for p in 0..self.m {
            let i0 = p * 3;
            let ln = lam.get(i0).copied().unwrap_or(0.0);
            let vn = v.get(i0).copied().unwrap_or(0.0);
            let rn = self.rn.get(p).copied().unwrap_or(1.0);
            if ln - rn * vn <= 0.0 {
                for c in 0..3 {
                    let r = i0 + c;
                    let val = -lam.get(r).copied().unwrap_or(0.0);
                    if val != 0.0 {
                        has_sep_nz = true;
                    }
                    if let Some(s) = dlam.get_mut(r) {
                        *s = val;
                    }
                    if let Some(s) = sep_delta.get_mut(r) {
                        *s = val;
                    }
                }
            } else {
                if let Some(slot) = act.get_mut(n_act) {
                    *slot = p;
                }
                n_act += 1;
            }
        }
        if n_act == 0 {
            return Some(dlam);
        }

        let mut sep_dv = [0.0; D];
        if has_sep_nz {
            for r in 0..self.dim {
                let mut sum = 0.0;
                if let Some(row) = self.k.get(r) {
                    for (&krc, &dc) in row.iter().zip(&sep_delta).take(self.dim) {
                        sum += krc * dc;
                    }
                }
                if let Some(s) = sep_dv.get_mut(r) {
                    *s = sum;
                }
            }
        }

        let rdim = n_act * 3;
        let mut jac = [[0.0; D]; D];
        let mut rhs = [0.0; D];
        for a_i in 0..n_act {
            let p = act.get(a_i).copied()?;
            self.fill_active_block(p, a_i, (&act, n_act), (lam, v, f, &sep_dv), (&mut jac, &mut rhs));
        }

        let sol = if rdim == 3 && lm <= 1e-7 {
            solve_3x3(&jac, &rhs).or_else(|| solve_lm(rdim, &jac, &rhs, lm))?
        } else {
            solve_lm(rdim, &jac, &rhs, lm)?
        };
        for a_i in 0..n_act {
            let p = act.get(a_i).copied()?;
            for c in 0..3 {
                if let (Some(dst), Some(&val)) = (dlam.get_mut(p * 3 + c), sol.get(a_i * 3 + c)) {
                    *dst = val;
                }
            }
        }
        Some(dlam)
    }

    /// Assembles the 3 condensed rows for active point `p` (at condensed block index `a_i`).
    fn fill_active_block(
        &self,
        p: usize,
        a_i: usize,
        (act, n_act): (&[usize; P], usize),
        (lam, v, f, sep_dv): (&[f64; D], &[f64; D], &[f64; D], &[f64; D]),
        (jac, rhs): (&mut [[f64; D]; D], &mut [f64; D]),
    ) {
        let (i0, i1, i2) = (p * 3, p * 3 + 1, p * 3 + 2);
        let (r0, r1, r2) = (a_i * 3, a_i * 3 + 1, a_i * 3 + 2);
        let ln = lam.get(i0).copied().unwrap_or(0.0);
        let t1 = lam.get(i1).copied().unwrap_or(0.0);
        let t2 = lam.get(i2).copied().unwrap_or(0.0);
        let vn = v.get(i0).copied().unwrap_or(0.0);
        let v1 = v.get(i1).copied().unwrap_or(0.0);
        let v2 = v.get(i2).copied().unwrap_or(0.0);
        let rn = self.rn.get(p).copied().unwrap_or(1.0);
        let rt = self.rt.get(p).copied().unwrap_or(1.0);
        let (fn_v, ft1_v, ft2_v) =
            (f.get(i0).copied().unwrap_or(0.0), f.get(i1).copied().unwrap_or(0.0), f.get(i2).copied().unwrap_or(0.0));
        let (sd0, sd1, sd2) = (
            sep_dv.get(i0).copied().unwrap_or(0.0),
            sep_dv.get(i1).copied().unwrap_or(0.0),
            sep_dv.get(i2).copied().unwrap_or(0.0),
        );

        if let Some(dst) = rhs.get_mut(r0) {
            *dst = fn_v + rn * sd0;
        }
        if let (Some(jr), Some(kr)) = (jac.get_mut(r0), self.k.get(i0)) {
            for b_i in 0..n_act {
                let q = act.get(b_i).copied().unwrap_or(0);
                for c in 0..3 {
                    if let (Some(slot), Some(&kval)) = (jr.get_mut(b_i * 3 + c), kr.get(q * 3 + c)) {
                        *slot = rn * kval;
                    }
                }
            }
        }

        let rad = self.mu * (ln - rn * vn);
        let (z1, z2) = (t1 - rt * v1, t2 - rt * v2);
        let zn = kn_math::det::sqrt(z1 * z1 + z2 * z2);
        if rad <= 0.0 {
            for (r, fv) in [(r1, ft1_v), (r2, ft2_v)] {
                if let Some(dst) = rhs.get_mut(r) {
                    *dst = fv;
                }
                if let Some(slot) = jac.get_mut(r).and_then(|row| row.get_mut(r)) {
                    *slot = 1.0;
                }
            }
        } else if zn <= rad {
            for (r, orig, fv, sd) in [(r1, i1, ft1_v, sd1), (r2, i2, ft2_v, sd2)] {
                if let Some(dst) = rhs.get_mut(r) {
                    *dst = fv + rt * sd;
                }
                if let (Some(jr), Some(kr)) = (jac.get_mut(r), self.k.get(orig)) {
                    for b_i in 0..n_act {
                        let q = act.get(b_i).copied().unwrap_or(0);
                        for c in 0..3 {
                            if let (Some(slot), Some(&kval)) = (jr.get_mut(b_i * 3 + c), kr.get(q * 3 + c)) {
                                *slot = rt * kval;
                            }
                        }
                    }
                }
            }
        } else {
            self.fill_sliding_rows(
                (i0, i1, i2),
                (r0, r1, r2),
                (act, n_act),
                (z1, z2, zn, rad),
                (rn, rt),
                (ft1_v, ft2_v, sd0, sd1, sd2),
                (jac, rhs),
            );
        }
    }

    /// Fills the two condensed tangent rows `(r1, r2)` for an active sliding point.
    #[expect(clippy::too_many_arguments, reason = "condensed per-point sliding Jacobian assembly")]
    fn fill_sliding_rows(
        &self,
        (i0, i1, i2): (usize, usize, usize),
        (r0, r1, r2): (usize, usize, usize),
        (act, n_act): (&[usize; P], usize),
        (z1, z2, zn, rad): (f64, f64, f64, f64),
        (rn, rt): (f64, f64),
        (ft1_v, ft2_v, sd0, sd1, sd2): (f64, f64, f64, f64, f64),
        (jac, rhs): (&mut [[f64; D]; D], &mut [f64; D]),
    ) {
        let inv_z = 1.0 / zn;
        let (d1, d2) = (z1 * inv_z, z2 * inv_z);
        let s = rad * inv_z;
        let (m00, m01, m11) = (d1 * d1 + (1.0 - s) * d2 * d2, s * d1 * d2, d2 * d2 + (1.0 - s) * d1 * d1);
        let (q00, q01, q11) = (s * rt * d2 * d2, -s * rt * d1 * d2, s * rt * d1 * d1);
        let (c_n1, c_n2) = (self.mu * rn * d1, self.mu * rn * d2);
        if let Some(dst) = rhs.get_mut(r1) {
            *dst = ft1_v + c_n1 * sd0 + q00 * sd1 + q01 * sd2;
        }
        if let Some(dst) = rhs.get_mut(r2) {
            *dst = ft2_v + c_n2 * sd0 + q01 * sd1 + q11 * sd2;
        }
        let (Some(kn), Some(kt1), Some(kt2)) = (self.k.get(i0), self.k.get(i1), self.k.get(i2)) else {
            return;
        };
        for b_i in 0..n_act {
            let q = act.get(b_i).copied().unwrap_or(0);
            for c in 0..3 {
                let col = b_i * 3 + c;
                let orig_c = q * 3 + c;
                let knc = kn.get(orig_c).copied().unwrap_or(0.0);
                let k1c = kt1.get(orig_c).copied().unwrap_or(0.0);
                let k2c = kt2.get(orig_c).copied().unwrap_or(0.0);
                if let Some(slot) = jac.get_mut(r1).and_then(|row| row.get_mut(col)) {
                    *slot = c_n1 * knc + q00 * k1c + q01 * k2c;
                }
                if let Some(slot) = jac.get_mut(r2).and_then(|row| row.get_mut(col)) {
                    *slot = c_n2 * knc + q01 * k1c + q11 * k2c;
                }
            }
        }
        if let Some(row1) = jac.get_mut(r1) {
            if let Some(slot) = row1.get_mut(r0) {
                *slot -= self.mu * d1;
            }
            if let Some(slot) = row1.get_mut(r1) {
                *slot += m00;
            }
            if let Some(slot) = row1.get_mut(r2) {
                *slot += m01;
            }
        }
        if let Some(row2) = jac.get_mut(r2) {
            if let Some(slot) = row2.get_mut(r0) {
                *slot -= self.mu * d2;
            }
            if let Some(slot) = row2.get_mut(r1) {
                *slot += m01;
            }
            if let Some(slot) = row2.get_mut(r2) {
                *slot += m11;
            }
        }
    }

    /// Projects `lam` strictly onto the feasible Coulomb cones (`n ≥ 0`, `|t| ≤ μ n`).
    fn project(&self, lam: &mut [f64; D]) {
        for p in 0..self.m {
            let (i0, i1, i2) = (p * 3, p * 3 + 1, p * 3 + 2);
            let ln = lam.get(i0).copied().unwrap_or(0.0).max(0.0);
            let mut t1 = lam.get(i1).copied().unwrap_or(0.0);
            let mut t2 = lam.get(i2).copied().unwrap_or(0.0);
            let lim = self.mu * ln;
            if lim <= 0.0 {
                (t1, t2) = (0.0, 0.0);
            } else {
                let tn = kn_math::det::sqrt(t1 * t1 + t2 * t2);
                if tn > lim {
                    let scale = lim / tn;
                    t1 *= scale;
                    t2 *= scale;
                }
            }
            if let Some(s) = lam.get_mut(i0) {
                *s = ln;
            }
            if let Some(s) = lam.get_mut(i1) {
                *s = t1;
            }
            if let Some(s) = lam.get_mut(i2) {
                *s = t2;
            }
        }
    }

    /// Runs Levenberg–Marquardt semi-smooth Newton and returns the accepted feasible impulse vector if every residual
    /// drops below `0.5 * SETTLED`.
    fn solve(&self) -> Option<[f64; D]> {
        let mut lam = self.lam0;
        self.project(&mut lam);
        let mut v = [0.0; D];
        let mut f = [0.0; D];
        let (mut phi, mut err_v) = self.eval(&lam, &mut v, &mut f);
        let mut prev_phi = phi;
        let mut best_lam = lam;
        let mut best_err = err_v;
        let mut lm = 1e-8_f64;

        for _ in 0..MAX_ITERS {
            if err_v <= 0.25 * SETTLED {
                break;
            }
            let Some(dlam) = self.newton_step(&lam, &v, &f, lm) else {
                lm = (lm * 100.0).max(1e-4);
                continue;
            };
            let phi_ref = phi.max(prev_phi);
            let mut alpha = 1.0;
            let mut accepted = false;
            let mut next_lam = [0.0; D];
            let mut next_v = [0.0; D];
            let mut next_f = [0.0; D];
            for _ in 0..5 {
                for c in 0..self.dim {
                    if let (Some(dst), Some(&lc), Some(&dc)) = (next_lam.get_mut(c), lam.get(c), dlam.get(c)) {
                        *dst = lc + alpha * dc;
                    }
                }
                let (phi_try, err_try) = self.eval(&next_lam, &mut next_v, &mut next_f);
                if phi_try.is_finite() && (phi_try <= (1.0 - 1e-4 * alpha) * phi_ref || err_try <= 0.25 * SETTLED) {
                    prev_phi = phi;
                    lam = next_lam;
                    v = next_v;
                    f = next_f;
                    phi = phi_try;
                    err_v = err_try;
                    if err_v < best_err {
                        best_err = err_v;
                        best_lam = lam;
                    }
                    lm = if alpha >= 1.0 { (lm * 0.1).max(1e-10) } else { (lm * 2.0).min(1e-1) };
                    accepted = true;
                    break;
                }
                alpha *= 0.5;
            }
            if !accepted {
                // Increase LM damping and retry on the next iteration rather than aborting immediately.
                lm = (lm * 100.0).max(1e-4);
                if lm > 1.0 {
                    break;
                }
            }
        }

        let mut out = if err_v <= best_err { lam } else { best_lam };
        self.project(&mut out);
        if !out.iter().take(self.dim).all(|x| x.is_finite()) {
            return None;
        }
        let (_, final_err) = self.eval(&out, &mut v, &mut f);
        if final_err.is_finite() && final_err <= 0.5 * SETTLED { Some(out) } else { None }
    }
}

/// Assembles the symmetric `dim × dim` Delassus matrix `K` and free velocity vector `u = v0 - K λ0`.
fn build_delassus<const D: usize>(
    dim: usize,
    ims: f64,
    (a_arm, b_arm, ia_r, ib_r): (&[DVec3; D], &[DVec3; D], &[DVec3; D], &[DVec3; D]),
    (v0, lam0): (&[f64; D], &[f64; D]),
    (k, u): (&mut [[f64; D]; D], &mut [f64; D]),
) {
    for r in 0..dim {
        let (aa, bb) = (a_arm.get(r).copied().unwrap_or(DVec3::ZERO), b_arm.get(r).copied().unwrap_or(DVec3::ZERO));
        let c_r = r % 3;
        for c in r..dim {
            let (ira, irb) = (ia_r.get(c).copied().unwrap_or(DVec3::ZERO), ib_r.get(c).copied().unwrap_or(DVec3::ZERO));
            let lin = if c_r == c % 3 { ims } else { 0.0 };
            let val = lin + aa.dot(ira) + bb.dot(irb);
            if let Some(slot) = k.get_mut(r).and_then(|row| row.get_mut(c)) {
                *slot = val;
            }
            if let Some(slot) = k.get_mut(c).and_then(|row| row.get_mut(r)) {
                *slot = val;
            }
        }
    }
    for r in 0..dim {
        let mut kv = 0.0;
        if let Some(row) = k.get(r) {
            for (&krc, &lc) in row.iter().zip(lam0).take(dim) {
                kv += krc * lc;
            }
        }
        if let (Some(su), Some(&v0r)) = (u.get_mut(r), v0.get(r)) {
            *su = v0r - kv;
        }
    }
}

/// Dispatches `try_step_sized` with stack arrays sized to 4 points (`12×12`) for standard box manifolds and 8 points
/// (`24×24`) for compound manifolds. Out of line, as few bundles come to it.
#[inline(never)]
pub(super) fn try_step<const N: usize>(
    e: &mut Ends,
    points: &mut [Point; N],
    (has, targets): (&[Mask; N], &Targets<N>),
    used: usize,
    (friction, inv_inertia): (Wide, &[WSym; 2]),
    todo: Mask,
) -> Mask {
    if !todo.any() || used == 0 {
        return Mask::default();
    }
    if used <= 4 {
        try_step_sized::<N, 4, 12>(e, points, (has, targets), used, (friction, inv_inertia), todo)
    } else {
        try_step_sized::<N, 8, 24>(e, points, (has, targets), used, (friction, inv_inertia), todo)
    }
}

/// Attempts an exact coupled Alart–Curnier LM semi-smooth Newton solve on every lane in `todo` with `1..=P` live
/// points. Returns the mask of lanes that converged to `< ½ SETTLED`.
fn try_step_sized<const N: usize, const P: usize, const D: usize>(
    e: &mut Ends,
    points: &mut [Point; N],
    (has, targets): (&[Mask; N], &Targets<N>),
    used: usize,
    (friction, inv_inertia): (Wide, &[WSym; 2]),
    todo: Mask,
) -> Mask {
    let mut solved = [false; LANES];
    for lane in 0..LANES {
        if !todo.lane(lane) {
            continue;
        }
        let Some((prob, idx)) =
            LaneProblem::<P, D>::extract(e, points, has, targets, used, (friction, inv_inertia, lane))
        else {
            continue;
        };
        let Some(lam) = prob.solve() else { continue };
        let mut du = DVec3::ZERO;
        let mut dwa = DVec3::ZERO;
        let mut dwb = DVec3::ZERO;
        for p in 0..prob.m {
            let Some(&pt_idx) = idx.get(p) else { continue };
            let Some(q) = points.get_mut(pt_idx) else { continue };
            for c in 0..3 {
                let row = p * 3 + c;
                let new_l = lam.get(row).copied().unwrap_or(0.0);
                let old_l = prob.lam0.get(row).copied().unwrap_or(0.0);
                let dl = new_l - old_l;
                if dl != 0.0 {
                    match c {
                        0 => du.x += dl * prob.ims,
                        1 => du.y += dl * prob.ims,
                        _ => du.z += dl * prob.ims,
                    }
                    dwa -= prob.ia_r.get(row).copied().unwrap_or(DVec3::ZERO) * dl;
                    dwb += prob.ib_r.get(row).copied().unwrap_or(DVec3::ZERO) * dl;
                }
                if let Some(slot) = q.lambda.get_mut(c) {
                    set_lane(slot, lane, new_l);
                }
            }
        }
        add_vec_lane(&mut e.u, lane, du);
        add_vec_lane(&mut e.wa, lane, dwa);
        add_vec_lane(&mut e.wb, lane, dwb);
        if let Some(flag) = solved.get_mut(lane) {
            *flag = true;
        }
    }
    Mask::from_flags(solved)
}

#[cfg(test)]
mod tests;
