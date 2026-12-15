//! Exact analytic cuboid–cuboid SAT + Sutherland–Hodgman face clipping for fast, zero-allocation narrow phase.
//!
//! Reference: Dirk Gregorius, "The Separating Axis Test Between Convex Polyhedra", GDC 2013; Box2D / Jolt
//! `CollideBoxVsBox`. Operates entirely in cuboid A's local frame given relative pose `(p, r)` of B in A (`p` = B's
//! centre in A, `r` = B's basis columns in A). Returns `None` when separated beyond `reach`, or `Some(Hit::NeedParry)`
//! for rare speculative vertex/corner gaps (`0 < sep <= reach`) whose clipped face projection is empty so the caller
//! falls back to `parry3d` without losing any speculative contact.

use kn_math::{DMat3, DVec3};

/// Maximum vertices produced by clipping a 4-vertex quad against 4 side planes.
pub(super) const MAX_VERTS: usize = 8;

/// Analytic cuboid–cuboid manifold outcome (contact points written directly into caller's stack buffer).
pub(super) enum BoxHit {
    /// Separated strictly beyond `reach`: no contact possible.
    Separated,
    /// Valid manifold: unit outward normal in A's local frame (from A toward B) and point count in `out`.
    Manifold { normal_a: DVec3, count: usize },
    /// Positive separation within `reach` with empty clipped face (e.g. corner-to-corner speculative gap): fall back.
    Fallback,
}

/// Component accessor (`0 => x, 1 => y, _ => z`) without slice indexing.
#[inline(always)]
const fn axis(v: DVec3, i: usize) -> f64 {
    match i {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    }
}

/// Unit coordinate axis vector in local frame.
#[inline(always)]
const fn basis(i: usize) -> DVec3 {
    match i {
        0 => DVec3::X,
        1 => DVec3::Y,
        _ => DVec3::Z,
    }
}

/// Column `j` of a `DMat3`.
#[inline(always)]
const fn col(m: &DMat3, j: usize) -> DVec3 {
    match j {
        0 => m.x_axis,
        1 => m.y_axis,
        _ => m.z_axis,
    }
}

/// Matrix entry `(row, col)`.
#[inline(always)]
const fn entry(m: &DMat3, row: usize, j: usize) -> f64 {
    axis(col(m, j), row)
}

/// Result of SAT over the 15 axes (3 A faces, 3 B faces, 9 edge-edge crosses).
#[derive(Clone, Copy)]
enum BestAxis {
    FaceA { idx: usize, sep: f64 },
    FaceB { idx: usize },
    Edge { ia: usize, ib: usize, axis_a: DVec3, sep: f64 },
}

/// Finds the axis of maximum signed separation across all 15 SAT axes, or returns `None` if separated past `reach`.
#[inline]
fn sat_axis(ha: DVec3, hb: DVec3, p: DVec3, r: &DMat3, reach: f64) -> Option<BestAxis> {
    let abs_r = DMat3::from_cols(r.x_axis.abs(), r.y_axis.abs(), r.z_axis.abs());
    let mut best_face = f64::NEG_INFINITY;
    let mut best_axis = BestAxis::FaceA { idx: 0, sep: f64::NEG_INFINITY };

    // 3 face axes of A.
    for i in 0..3 {
        let ra = axis(ha, i);
        let rb = entry(&abs_r, i, 0) * hb.x + entry(&abs_r, i, 1) * hb.y + entry(&abs_r, i, 2) * hb.z;
        let sep = axis(p, i).abs() - (ra + rb);
        if sep > reach {
            return None;
        }
        if sep > best_face {
            best_face = sep;
            best_axis = BestAxis::FaceA { idx: i, sep };
        }
    }

    // 3 face axes of B.
    let p_in_b = r.transpose() * p;
    for j in 0..3 {
        let ra = axis(col(&abs_r, j), 0) * ha.x + axis(col(&abs_r, j), 1) * ha.y + axis(col(&abs_r, j), 2) * ha.z;
        let rb = axis(hb, j);
        let sep = axis(p_in_b, j).abs() - (ra + rb);
        if sep > reach {
            return None;
        }
        if sep > best_face {
            best_face = sep;
            best_axis = BestAxis::FaceB { idx: j };
        }
    }

    // Prefer face axes over edge-edge axes (Gregorius GDC 2013): an edge axis must strictly beat `best_face`.
    let mut best_edge = best_face + 1e-5 + 0.005 * best_face.abs();
    let mut best = best_axis;

    // 9 edge-edge axes `e_ia x r_ib`.
    for ia in 0..3 {
        let ea = basis(ia);
        let (a1, a2) = ((ia + 1) % 3, (ia + 2) % 3);
        for ib in 0..3 {
            let eb = col(r, ib);
            let ax = ea.cross(eb);
            let len_sq = ax.length_squared();
            if len_sq <= 1e-12 {
                continue;
            }
            let (b1, b2) = ((ib + 1) % 3, (ib + 2) % 3);
            let ra = axis(ha, a1) * entry(&abs_r, a2, ib) + axis(ha, a2) * entry(&abs_r, a1, ib);
            let rb = axis(hb, b1) * entry(&abs_r, ia, b2) + axis(hb, b2) * entry(&abs_r, ia, b1);
            let inv_len = 1.0 / len_sq.sqrt();
            let sep = (p.dot(ax).abs() - (ra + rb)) * inv_len;
            if sep > reach {
                return None;
            }
            if sep > best_edge {
                best_edge = sep;
                let dir = if p.dot(ax) < 0.0 { -ax * inv_len } else { ax * inv_len };
                best = BestAxis::Edge { ia, ib, axis_a: dir, sep };
            }
        }
    }
    Some(best)
}

/// Clips polygon `src[..src_len]` against half-space `v[coord] * sign <= limit`, writing to `dst`.
#[inline]
fn clip_plane(
    src: &[DVec3; MAX_VERTS],
    src_len: usize,
    coord: usize,
    sign: f64,
    limit: f64,
) -> ([DVec3; MAX_VERTS], usize) {
    let mut dst = [DVec3::ZERO; MAX_VERTS];
    let mut out = 0_usize;
    if src_len == 0 {
        return (dst, 0);
    }
    let mut prev = src.get(src_len - 1).copied().unwrap_or(DVec3::ZERO);
    let mut prev_d = axis(prev, coord) * sign - limit;
    for &curr in src.iter().take(src_len) {
        let curr_d = axis(curr, coord) * sign - limit;
        if prev_d <= 0.0 {
            if curr_d <= 0.0 {
                if let Some(slot) = dst.get_mut(out) {
                    *slot = curr;
                    out += 1;
                }
            } else {
                let t = prev_d / (prev_d - curr_d);
                if let Some(slot) = dst.get_mut(out) {
                    *slot = prev + (curr - prev) * t;
                    out += 1;
                }
            }
        } else if curr_d <= 0.0 {
            let t = prev_d / (prev_d - curr_d);
            if let Some(slot) = dst.get_mut(out) {
                *slot = prev + (curr - prev) * t;
                out += 1;
            }
            if let Some(slot) = dst.get_mut(out) {
                *slot = curr;
                out += 1;
            }
        }
        prev = curr;
        prev_d = curr_d;
    }
    (dst, out)
}

/// Builds the 4 vertices of the incident box's face most anti-parallel to `n_ref` (expressed in reference box frame),
/// where incident box has half-extents `h_inc` and pose `(p_inc, r_inc)` in the reference box frame.
fn incident_quad(h_inc: DVec3, p_inc: DVec3, r_inc: &DMat3, n_ref: DVec3) -> [DVec3; MAX_VERTS] {
    let n_in_inc = r_inc.transpose() * n_ref;
    let (ax, ay, az) = (n_in_inc.x.abs(), n_in_inc.y.abs(), n_in_inc.z.abs());
    let inc_axis = if ax >= ay && ax >= az {
        0
    } else if ay >= az {
        1
    } else {
        2
    };
    let inc_sign = if axis(n_in_inc, inc_axis) > 0.0 { -1.0 } else { 1.0 };
    let (u, v) = ((inc_axis + 1) % 3, (inc_axis + 2) % 3);
    let center = p_inc + col(r_inc, inc_axis) * (inc_sign * axis(h_inc, inc_axis));
    let du = col(r_inc, u) * axis(h_inc, u);
    let dv = col(r_inc, v) * axis(h_inc, v);
    let mut quad = [DVec3::ZERO; MAX_VERTS];
    let [q0, q1, q2, q3, ..] = &mut quad;
    *q0 = center - du - dv;
    *q1 = center + du - dv;
    *q2 = center + du + dv;
    *q3 = center - du + dv;
    quad
}

/// Clips the incident quad against the reference face's 4 side planes and collects contact points within `reach`.
#[expect(clippy::too_many_arguments, reason = "analytic cuboid face clipping in reference local frame")]
fn face_manifold(
    h_ref: DVec3,
    ref_axis: usize,
    ref_sign: f64,
    h_inc: DVec3,
    p_inc: DVec3,
    r_inc: &DMat3,
    reach: f64,
    ref_is_a: bool,
    p_ab: DVec3,
    r_ab: &DMat3,
    out: &mut [(DVec3, DVec3); MAX_VERTS],
) -> BoxHit {
    let n_ref = basis(ref_axis) * ref_sign;
    let mut poly = incident_quad(h_inc, p_inc, r_inc, n_ref);
    let mut len = 4_usize;
    let (u, v) = ((ref_axis + 1) % 3, (ref_axis + 2) % 3);
    let (hu, hv) = (axis(h_ref, u), axis(h_ref, v));
    for (coord, sign, lim) in [(u, 1.0, hu), (u, -1.0, hu), (v, 1.0, hv), (v, -1.0, hv)] {
        (poly, len) = clip_plane(&poly, len, coord, sign, lim);
        if len == 0 {
            return BoxHit::Fallback;
        }
    }
    let h_n = axis(h_ref, ref_axis);
    let r_ba = r_ab.transpose();
    let mut count = 0_usize;
    for &vert in poly.iter().take(len) {
        let dist = vert.dot(n_ref) - h_n;
        if dist <= reach {
            let on_ref = vert - n_ref * dist;
            let pair = if ref_is_a { (on_ref, r_ba * (vert - p_ab)) } else { (p_ab + *r_ab * vert, on_ref) };
            if let Some(slot) = out.get_mut(count) {
                *slot = pair;
                count += 1;
            }
        }
    }
    if count == 0 {
        return BoxHit::Fallback;
    }
    let normal_a = if ref_is_a { n_ref } else { -(*r_ab * n_ref) };
    BoxHit::Manifold { normal_a, count }
}

/// Closest points between the supporting edges of A (axis `ia`) and B (axis `ib`) along edge-edge axis `n_a` (A->B).
#[expect(clippy::too_many_arguments, reason = "analytic cuboid edge-edge closest points")]
fn edge_manifold(
    ha: DVec3,
    hb: DVec3,
    p: DVec3,
    r: &DMat3,
    ia: usize,
    ib: usize,
    n_a: DVec3,
    out: &mut [(DVec3, DVec3); MAX_VERTS],
) -> BoxHit {
    let (a1, a2) = ((ia + 1) % 3, (ia + 2) % 3);
    let mut pa = DVec3::ZERO;
    let set = |v: &mut DVec3, idx: usize, val: f64| match idx {
        0 => v.x = val,
        1 => v.y = val,
        _ => v.z = val,
    };
    set(&mut pa, a1, if axis(n_a, a1) >= 0.0 { axis(ha, a1) } else { -axis(ha, a1) });
    set(&mut pa, a2, if axis(n_a, a2) >= 0.0 { axis(ha, a2) } else { -axis(ha, a2) });
    let da = basis(ia);
    let la = axis(ha, ia);

    let n_in_b = r.transpose() * n_a;
    let (b1, b2) = ((ib + 1) % 3, (ib + 2) % 3);
    let mut pb_local = DVec3::ZERO;
    set(&mut pb_local, b1, if axis(n_in_b, b1) >= 0.0 { -axis(hb, b1) } else { axis(hb, b1) });
    set(&mut pb_local, b2, if axis(n_in_b, b2) >= 0.0 { -axis(hb, b2) } else { axis(hb, b2) });
    let pb = p + *r * pb_local;
    let db = col(r, ib);
    let lb = axis(hb, ib);

    // Closest points on segments `pa + s * da` (`s in [-la, la]`) and `pb + t * db` (`t in [-lb, lb]`).
    let k = da.dot(db);
    let w0 = pa - pb;
    let a_dot = da.dot(w0);
    let b_dot = db.dot(w0);
    let denom = 1.0 - k * k;
    let (s, t) = if denom > 1e-12 {
        let s_raw = (k * b_dot - a_dot) / denom;
        let s = s_raw.clamp(-la, la);
        let t = (k * s + b_dot).clamp(-lb, lb);
        let s = (k * t - a_dot).clamp(-la, la);
        (s, t)
    } else {
        (0.0, 0.0)
    };
    let ca_in_a = pa + da * s;
    let cb_in_a = pb + db * t;
    let cb_in_b = r.transpose() * (cb_in_a - p);
    if let Some(slot) = out.first_mut() {
        *slot = (ca_in_a, cb_in_b);
    }
    BoxHit::Manifold { normal_a: n_a, count: 1 }
}

/// Analytic cuboid–cuboid contact manifold given half-extents `ha`, `hb`, and B's pose `(p, r)` in A's local frame.
pub(super) fn collide_cuboids(
    ha: DVec3,
    hb: DVec3,
    p: DVec3,
    r: &DMat3,
    reach: f64,
    out: &mut [(DVec3, DVec3); MAX_VERTS],
) -> BoxHit {
    let Some(best) = sat_axis(ha, hb, p, r, reach) else {
        return BoxHit::Separated;
    };
    match best {
        BestAxis::FaceA { idx, sep } => {
            if sep > 0.0 && (p.length_squared() > (ha + hb).length_squared() * 4.0) {
                return BoxHit::Fallback;
            }
            let sign = if axis(p, idx) >= 0.0 { 1.0 } else { -1.0 };
            face_manifold(ha, idx, sign, hb, p, r, reach, true, p, r, out)
        }
        BestAxis::FaceB { idx, .. } => {
            let r_ba = r.transpose();
            let p_a_in_b = -(r_ba * p);
            let sign = if axis(p_a_in_b, idx) >= 0.0 { 1.0 } else { -1.0 };
            face_manifold(hb, idx, sign, ha, p_a_in_b, &r_ba, reach, false, p, r, out)
        }
        BestAxis::Edge { ia, ib, axis_a, sep } => {
            if sep > 0.0 {
                return BoxHit::Fallback;
            }
            edge_manifold(ha, hb, p, r, ia, ib, axis_a, out)
        }
    }
}

#[cfg(test)]
mod tests {
    use kn_math::{DMat3, DQuat, DVec3};
    use parry3d_f64::math::Pose as PPose;
    use parry3d_f64::query::{ContactManifold, DefaultQueryDispatcher, PersistentQueryDispatcher};
    use parry3d_f64::shape::Cuboid;

    use super::{BoxHit, MAX_VERTS, collide_cuboids};

    #[test]
    fn stacked_cubes_produce_four_point_face_manifold_matching_parry() {
        let h = DVec3::splat(0.15);
        let p = DVec3::new(0.01, 0.298, -0.02);
        let r = DMat3::IDENTITY;
        let mut pts = [(DVec3::ZERO, DVec3::ZERO); MAX_VERTS];
        let hit = collide_cuboids(h, h, p, &r, 0.005, &mut pts);
        let BoxHit::Manifold { normal_a, count } = hit else {
            assert!(matches!(hit, BoxHit::Manifold { .. }), "expected face manifold for stacked cubes");
            return;
        };
        assert_eq!(count, 4);
        assert!((normal_a - DVec3::Y).length() < 1e-12);
        for &(la, lb) in pts.iter().take(count) {
            let dist = (p + lb - la).dot(normal_a);
            assert!((dist - (-0.002)).abs() < 1e-12, "unexpected dist {dist}");
        }
    }

    #[test]
    fn separated_cubes_beyond_reach_are_rejected() {
        let h = DVec3::splat(0.15);
        let p = DVec3::new(0.33, 0.0, 0.0);
        let r = DMat3::IDENTITY;
        let mut pts = [(DVec3::ZERO, DVec3::ZERO); MAX_VERTS];
        assert!(matches!(collide_cuboids(h, h, p, &r, 0.022, &mut pts), BoxHit::Separated));
    }

    #[test]
    fn tilted_edge_edge_and_face_b_depths_agree_with_parry() {
        let ha = DVec3::new(0.3, 0.15, 0.2);
        let hb = DVec3::new(0.15, 0.15, 0.15);
        let ca = Cuboid::new(ha);
        let cb = Cuboid::new(hb);
        let disp = DefaultQueryDispatcher;
        let cases = [
            // Face B reference: cube rotated 25° around Z pressing down on wide box A.
            (DVec3::new(0.05, 0.31, 0.02), DQuat::from_rotation_z(0.45)),
            // Crossed edges: 45° rotated around X and Y.
            (DVec3::new(0.36, 0.20, 0.0), DQuat::from_rotation_x(0.785) * DQuat::from_rotation_y(0.785)),
        ];
        for (p, q) in cases {
            let r = DMat3::from_quat(q);
            let mut pts = [(DVec3::ZERO, DVec3::ZERO); MAX_VERTS];
            let hit = collide_cuboids(ha, hb, p, &r, 0.005, &mut pts);
            let mut manifolds: Vec<ContactManifold<(), ()>> = Vec::new();
            let pos12 = PPose::from_parts(p, q);
            assert!(disp.contact_manifolds(&pos12, &ca, &cb, 0.005, &mut manifolds, &mut None).is_ok());
            let parry_min =
                manifolds.iter().flat_map(|m| m.points.iter()).map(|pt| pt.dist).fold(f64::INFINITY, f64::min);
            if parry_min < -1e-6 {
                let BoxHit::Manifold { normal_a, count } = hit else {
                    assert!(
                        matches!(hit, BoxHit::Manifold { .. }),
                        "expected manifold when parry depth is {parry_min}"
                    );
                    return;
                };
                assert!(count >= 1);
                let our_min = pts
                    .iter()
                    .take(count)
                    .map(|&(la, lb)| (p + r * lb - la).dot(normal_a))
                    .fold(f64::INFINITY, f64::min);
                assert!((our_min - parry_min).abs() < 2e-3, "depth mismatch: analytic {our_min} vs parry {parry_min}");
            }
        }
    }
}
