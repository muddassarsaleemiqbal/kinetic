//! Exact two-point Schur-complement friction solve for sliding lanes with two loaded points.
//!
//! When a slender body rests on two close contact points where one saturates its Coulomb disk (`|t₀| = μ λₙ,₀`) and
//! the other sticks (`v₁ = 0`, `|t₁| ≤ μ λₙ,₁`), their 2×2 tangent blocks are nearly collinear (`K₀₁ ≈ 0.99 K₀₀`),
//! so per-point Gauss-Seidel has spectral radius `ρ ≈ 0.99` and fails to converge in 32 sweeps. Eliminating the
//! sticking point (`t₁ = −K₁₁⁻¹ (u₁ + K₁₀ t₀)`) reduces the sliding point to an exact 2×2 Schur complement
//! `S₀₀ = K₀₀ − K₀₁ K₁₁⁻¹ K₁₀` (rank-1 along the normal-to-chord direction for coplanar rigid points, rank-2 when
//! tilted), giving exact Coulomb complementarity in a single sweep.

use super::patch::{AT_LIMIT, Rows};
use super::{Ends, Row};
use crate::lone::bundle::Point;
use crate::lone::wide::{LANES, Mask, WVec, Wide};
use crate::solve::disk_block;

/// Dot product of two lane-indexed `WVec`s in lane `lane`.
#[inline(always)]
fn dot_lane(a: &WVec, b: &WVec, lane: usize) -> f64 {
    a.x.lane(lane) * b.x.lane(lane) + a.y.lane(lane) * b.y.lane(lane) + a.z.lane(lane) * b.z.lane(lane)
}

/// Cross-coupling 2×2 block `K₀₁ = J₀ M⁻¹ J₁ᵀ` (row-major `[c00, c01, c10, c11]`) for lane `lane`.
#[inline(always)]
fn cross_block(ims: f64, (r1a, r2a): (&Row, &Row), (r1b, r2b): (&Row, &Row), lane: usize) -> [f64; 4] {
    let dot = |ra: &Row, rb: &Row| dot_lane(&ra.a.vector(), &rb.ia, lane) + dot_lane(&ra.b.vector(), &rb.ib, lane);
    [ims + dot(r1a, r1b), dot(r1a, r2b), dot(r2a, r1b), ims + dot(r2a, r2b)]
}

/// Attempts an exact two-point solve where point `sl` may slide (`|t_sl| ≤ lim_sl`) and point `st` sticks
/// (`v_st = 0`, `|t_st| ≤ lim_st`). `k_cs` is `K_{sl,st}` row-major `[c00, c01, c10, c11]`.
fn try_one_sticks(
    k_sl: [f64; 3],
    k_st: [f64; 3],
    k_cs: [f64; 4],
    u_sl: [f64; 2],
    u_st: [f64; 2],
    lim_sl: f64,
    lim_st: f64,
) -> Option<([f64; 2], [f64; 2])> {
    let [a, b, c] = k_st;
    let tr_st = a + c;
    let det_st = a * c - b * b;
    if det_st <= 1e-18 * tr_st * tr_st || tr_st <= 0.0 {
        return None;
    }
    let inv = 1.0 / det_st;
    // `K_st⁻¹`, symmetric: `[inv00, inv01, inv11]`.
    let (inv00, inv01, inv11) = (c * inv, -b * inv, a * inv);
    let [c00, c01, c10, c11] = k_cs;
    let m00 = c00 * inv00 + c01 * inv01;
    let m01 = c00 * inv01 + c01 * inv11;
    let m10 = c10 * inv00 + c11 * inv01;
    let m11 = c10 * inv01 + c11 * inv11;

    let ([k_sl00, k_sl01, k_sl11], [u_sl0, u_sl1], [u_st0, u_st1]) = (k_sl, u_sl, u_st);
    let s00 = k_sl00 - (m00 * c00 + m01 * c01);
    let s01 = k_sl01 - (m00 * c10 + m01 * c11);
    let s11 = k_sl11 - (m10 * c10 + m11 * c11);
    let ut0 = u_sl0 - (m00 * u_st0 + m01 * u_st1);
    let ut1 = u_sl1 - (m10 * u_st0 + m11 * u_st1);

    let tr_s = s00 + s11;
    if tr_s <= 1e-18 {
        return None;
    }
    let det_s = s00 * s11 - s01 * s01;
    let (tx, ty) = if det_s > 1e-10 * tr_s * tr_s {
        disk_block([0.0, 0.0], [ut0, ut1], [s00, s01, s11], lim_sl)
    } else {
        // Coplanar rigid pair: `S` is rank-1 along the direction perpendicular to the two points' chord.
        let (vx, vy) = if s00 >= s11 { (s00, s01) } else { (s01, s11) };
        let norm = kn_math::det::sqrt(vx * vx + vy * vy);
        if norm <= 1e-18 {
            return None;
        }
        let (qx, qy) = (vx / norm, vy / norm);
        let uq = qx * ut0 + qy * ut1;
        // Verify `u_tilde` lies in the range of `S` (no non-rigid slip along the chord null space).
        let (rx, ry) = (ut0 - uq * qx, ut1 - uq * qy);
        if rx * rx + ry * ry > 1e-8 * (ut0 * ut0 + ut1 * ut1 + 1.0) {
            return None;
        }
        let sq = qx * (s00 * qx + s01 * qy) + qy * (s01 * qx + s11 * qy);
        if sq <= 1e-18 {
            return None;
        }
        let alpha = (-uq / sq).clamp(-lim_sl, lim_sl);
        (alpha * qx, alpha * qy)
    };

    let r0 = u_st0 + c00 * tx + c10 * ty;
    let r1 = u_st1 + c01 * tx + c11 * ty;
    let sx = -(inv00 * r0 + inv01 * r1);
    let sy = -(inv01 * r0 + inv11 * r1);
    if sx * sx + sy * sy <= lim_st * lim_st * (1.0 + AT_LIMIT) { Some(([tx, ty], [sx, sy])) } else { None }
}

/// For each lane in `slides` that has exactly two loaded points (`μ λₙ > 0`), attempts an exact two-point Schur
/// complement solve (one point sliding or both sticking, the other sticking). Returns `(solved_mask, new1, new2)`
/// where `new1`/`new2` hold the solved impulses in `solved_mask` lanes (and 0 on unloaded points of those lanes).
///
/// Strictly lane-independent: each lane reads and writes only its own scalar data.
pub(super) fn solve_two_point<const N: usize>(
    e: &Ends,
    points: &[Point; N],
    rows_ref: &Rows<N>,
    has: &[Mask; N],
    used: usize,
    (slides, friction, fold): (Mask, Wide, Wide),
) -> (Mask, [Wide; N], [Wide; N]) {
    let mut solved = [false; LANES];
    let mut out1 = [[0.0; LANES]; N];
    let mut out2 = [[0.0; LANES]; N];
    if used < 2 || !slides.any() {
        return (Mask::default(), [Wide::ZERO; N], [Wide::ZERO; N]);
    }
    let fold_l = fold.lanes();
    let mu_l = friction.lanes();
    let ims_l = e.ims.lanes();
    for lane in 0..LANES {
        if !slides.lane(lane) {
            continue;
        }
        let mu = mu_l.get(lane).copied().unwrap_or(0.0);
        if mu <= 0.0 {
            continue;
        }
        let mut idx = [0_usize; 2];
        let mut lim = [0.0_f64; 2];
        let mut count = 0_usize;
        let mut dirty_unloaded = false;
        for (k, (q, &on)) in points.iter().zip(has).enumerate().take(used) {
            if !on.lane(lane) {
                continue;
            }
            let [lambda_n, lambda_t1, lambda_t2] = q.lambda;
            let n = lambda_n.lane(lane);
            if n > 0.0 {
                if count < 2
                    && let (Some(si), Some(sl)) = (idx.get_mut(count), lim.get_mut(count))
                {
                    *si = k;
                    *sl = mu * n;
                }
                count += 1;
            } else if lambda_t1.lane(lane) != 0.0 || lambda_t2.lane(lane) != 0.0 {
                dirty_unloaded = true;
            }
        }
        if count != 2 || dirty_unloaded {
            continue;
        }
        let ([i0, i1], [lim0, lim1]) = (idx, lim);
        let (Some(q0), Some(q1)) = (points.get(i0), points.get(i1)) else { continue };
        let (Some((r1a, r2a, ka)), Some((r1b, r2b, kb))) = (rows_ref.get(i0), rows_ref.get(i1)) else { continue };
        let fl = fold_l.get(lane).copied().unwrap_or(0.0);
        let ims = ims_l.get(lane).copied().unwrap_or(0.0);
        let k00 = [ka.0.lane(lane), ka.1.lane(lane), ka.2.lane(lane)];
        let k11 = [kb.0.lane(lane), kb.1.lane(lane), kb.2.lane(lane)];
        let k01 = cross_block(ims, (r1a, r2a), (r1b, r2b), lane);
        // Each point's friction impulses and drifts (the rows after the normal).
        let ([_, l0_1, l0_2], [_, d0_1, d0_2]) = (q0.lambda, q0.drift);
        let ([_, l1_1, l1_2], [_, d1_1, d1_2]) = (q1.lambda, q1.drift);
        let (t0_1, t0_2) = (l0_1.lane(lane), l0_2.lane(lane));
        let (t1_1, t1_2) = (l1_1.lane(lane), l1_2.lane(lane));
        let v0_1 = e.row_velocity(r1a).lane(lane) + d0_1.lane(lane) * fl;
        let v0_2 = e.row_velocity(r2a).lane(lane) + d0_2.lane(lane) * fl;
        let v1_1 = e.row_velocity(r1b).lane(lane) + d1_1.lane(lane) * fl;
        let v1_2 = e.row_velocity(r2b).lane(lane) + d1_2.lane(lane) * fl;
        // Point 0's own block, point 1's, and the cross block between them (row-major).
        let ([a00, a01, a11], [b00, b01, b11], [c00, c01, c10, c11]) = (k00, k11, k01);
        let u0 = [
            v0_1 - (a00 * t0_1 + a01 * t0_2) - (c00 * t1_1 + c01 * t1_2),
            v0_2 - (a01 * t0_1 + a11 * t0_2) - (c10 * t1_1 + c11 * t1_2),
        ];
        let u1 = [
            v1_1 - (c00 * t0_1 + c10 * t0_2) - (b00 * t1_1 + b01 * t1_2),
            v1_2 - (c01 * t0_1 + c11 * t0_2) - (b01 * t1_1 + b11 * t1_2),
        ];
        let ans = try_one_sticks(k00, k11, k01, u0, u1, lim0, lim1).or_else(|| {
            let k10 = [c00, c10, c01, c11];
            try_one_sticks(k11, k00, k10, u1, u0, lim1, lim0).map(|(b, a)| (a, b))
        });
        if let Some(([n0_1, n0_2], [n1_1, n1_2])) = ans {
            if let Some(s) = solved.get_mut(lane) {
                *s = true;
            }
            if let (Some(a1), Some(a2)) =
                (out1.get_mut(i0).and_then(|r| r.get_mut(lane)), out2.get_mut(i0).and_then(|r| r.get_mut(lane)))
            {
                (*a1, *a2) = (n0_1, n0_2);
            }
            if let (Some(b1), Some(b2)) =
                (out1.get_mut(i1).and_then(|r| r.get_mut(lane)), out2.get_mut(i1).and_then(|r| r.get_mut(lane)))
            {
                (*b1, *b2) = (n1_1, n1_2);
            }
        }
    }
    (Mask::from_flags(solved), out1.map(Wide::new), out2.map(Wide::new))
}
