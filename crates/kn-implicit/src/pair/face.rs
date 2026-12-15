//! Compact face-level contact PGS solver for `kn-implicit`: packs all points of a flat contact face (up to 4 corners
//! sharing the same `(body_a, body_b, normal, friction)`) into a single cache-local unit with one velocity load/store
//! per face, per-point normal rows, and a single centre-of-pressure 2D tangent + 1D twist friction projection on the
//! Howe–Cutkosky ellipsoidal limit surface.
//!
//! Accumulated impulses live inline inside [`Face`] so Gauss-Seidel sweeps stream a single contiguous `&mut [Face]`
//! slice with zero branch dispatch or secondary array indirection. Cold write-back metadata lives in a parallel
//! `FaceCold` slice read only once after sweeps finish.

use kn_math::DVec3;

use super::{BAUMGARTE, PairContact, SLOP, carrier_of};
use crate::body::{Body, InvInertia};

/// Maximum corners packed inline in one compact face (matching `reduce::keep`'s 4-point cap).
const MAX_FACE_PTS: usize = 4;

/// Relative-velocity change threshold (m/s) below which a face update is treated as settled for dirty-body skipping
/// (half of `kn-constraint`'s `SETTLED = 1e-4`).
const DIRTY_DV: f64 = 5e-5;

/// Minimum in-plane spread (m²) needed to enable the face twist friction row.
const MIN_SPREAD: f64 = 1e-10;

/// One normal contact corner inside a compact face (hot fields only).
#[derive(Clone, Copy, Debug, Default)]
struct NormalPt {
    ja: DVec3,
    jb: DVec3,
    wa: DVec3,
    wb: DVec3,
    mass: f64,
    bias: f64,
    reach: f64,
    imp: f64,
}

/// Cold write-back data for one [`Face`], read only once after sweeps finish.
#[derive(Clone, Copy, Debug, Default)]
struct FaceCold {
    contact_start: usize,
    count: usize,
    inv_count: f64,
    twist_share: [[f64; 2]; MAX_FACE_PTS],
}

/// One tangent row at the face centre of pressure.
#[derive(Clone, Copy, Debug, Default)]
struct TanRow {
    ja: DVec3,
    jb: DVec3,
    wa: DVec3,
    wb: DVec3,
    mass: f64,
}

impl TanRow {
    #[inline]
    fn new(d: DVec3, (ma, iia, ra): (f64, InvInertia, DVec3), (mb, iib, rb): (f64, InvInertia, DVec3)) -> Self {
        let (ja, jb) = (ra.cross(d), rb.cross(d));
        let (wa, wb) = (iia.mul_vec(ja), iib.mul_vec(jb));
        let k = ma + mb + ja.dot(wa) + jb.dot(wb);
        Self { ja, jb, wa, wb, mass: if k > 0.0 { 1.0 / k } else { 0.0 } }
    }

    #[inline(always)]
    fn speed(&self, d: DVec3, a: &(DVec3, DVec3), b: &(DVec3, DVec3)) -> f64 {
        d.dot(b.0 - a.0) + self.jb.dot(b.1) - self.ja.dot(a.1)
    }
}

/// One packed contact face ready for Gauss-Seidel sweeps (hot fields + inline impulses).
#[derive(Clone, Copy, Debug)]
struct Face {
    sa: usize,
    sb: usize,
    count: usize,
    ma: f64,
    mb: f64,
    ims: f64,
    n: DVec3,
    t1: DVec3,
    t2: DVec3,
    friction: f64,
    twists: bool,
    tw_mass: f64,
    tw_wa: DVec3,
    tw_wb: DVec3,
    r1: TanRow,
    r2: TanRow,
    imp_t: [f64; 3],
    pts: [NormalPt; MAX_FACE_PTS],
}

/// `c`'s two velocity slots: its carriers', or `fixed_slot` for a static surface's side.
pub(super) fn slots(c: &PairContact, bodies: &[Body], fixed_slot: usize) -> (usize, usize) {
    let sa = if c.body_a == usize::MAX { fixed_slot } else { carrier_of(bodies, c.body_a) };
    (sa, carrier_of(bodies, c.body_b))
}

/// Scratch buffers reused across steps for face-based sweeps.
#[derive(Clone, Debug, Default)]
pub(super) struct FaceSweeps {
    runs: Vec<(usize, usize)>,
    order: Vec<usize>,
    colours: Vec<usize>,
    masks: Vec<u64>,
    faces: Vec<Face>,
    cold: Vec<FaceCold>,
}

impl FaceSweeps {
    /// Packs `contacts` into coloured [`Face`]s, applies loose-body warm starts, runs up to `max_iters` dirty-tracked
    /// Gauss-Seidel sweeps on `vel` directly (`vel[fixed_slot]` is a trailing zero velocity slot for static surfaces),
    /// and writes the final impulses back to `contacts`.
    #[expect(clippy::too_many_arguments, reason = "pair sweep state passed without allocation")]
    pub(super) fn run(
        &mut self,
        contacts: &mut [PairContact],
        bodies: &[Body],
        group_of: &[Option<usize>],
        inv_m: &[(u32, f64, InvInertia)],
        inv_m_gen: u32,
        inv_h: f64,
        vel: &mut [(DVec3, DVec3)],
        max_iters: usize,
    ) {
        let fixed_slot = vel.len().saturating_sub(1);
        kn_math::profile::phase("pairs.colour", || {
            self.group(contacts);
            super::colour::order(
                self.runs
                    .iter()
                    .map(|&(s, _)| contacts.get(s).map_or((fixed_slot, fixed_slot), |c| slots(c, bodies, fixed_slot))),
                fixed_slot,
                &mut self.masks,
                &mut self.colours,
                &mut self.order,
            );
        });
        kn_math::profile::phase("pairs.prep", || {
            self.faces.clear();
            self.cold.clear();
            for &(start, len) in self.order.iter().filter_map(|&r| self.runs.get(r)) {
                let Some(slice) = contacts.get(start..start + len) else { continue };
                if let Some((face, cold)) =
                    Face::new(slice, start, bodies, group_of, (inv_m, inv_m_gen), inv_h, fixed_slot, vel)
                {
                    self.faces.push(face);
                    self.cold.push(cold);
                }
            }
        });
        kn_math::profile::phase("pairs.sweeps", || {
            run_sweeps(&mut self.faces, vel, fixed_slot, max_iters);
        });
        for (cold, face) in self.cold.iter().zip(&self.faces) {
            cold.write_back(face, contacts);
        }
    }

    /// Groups sorted `contacts` into face runs of up to [`MAX_FACE_PTS`] points sharing `(body_a, body_b, normal, friction)`.
    fn group(&mut self, contacts: &[PairContact]) {
        self.runs.clear();
        let mut start = 0_usize;
        for (i, c) in contacts.iter().enumerate() {
            let same = i - start < MAX_FACE_PTS
                && contacts.get(start).is_some_and(|s| {
                    (s.body_a, s.body_b) == (c.body_a, c.body_b) && s.normal == c.normal && s.friction == c.friction
                });
            if !same {
                if i > start {
                    self.runs.push((start, i - start));
                }
                start = i;
            }
        }
        if start < contacts.len() {
            self.runs.push((start, contacts.len() - start));
        }
    }
}

/// Reconciles any difference between per-point warm-start tangent impulses and the CoP + twist representation on KKT
/// sides (whose warm start was applied per-point in `sync_kkt_warm`).
#[expect(clippy::too_many_arguments, reason = "warm-start reconciliation helper for Face::new")]
fn reconcile_warm_kkt(
    slice: &[PairContact],
    count: usize,
    cold: &FaceCold,
    [f1, f2, tau]: [f64; 3],
    (t1, t2): (DVec3, DVec3),
    (kkt_a, sa, ma, iia, xa): (bool, usize, f64, InvInertia, DVec3),
    (kkt_b, sb, mb, iib, xb): (bool, usize, f64, InvInertia, DVec3),
    vel: &mut [(DVec3, DVec3)],
) {
    let (mut df, mut dqa, mut dqb) = (DVec3::ZERO, DVec3::ZERO, DVec3::ZERO);
    for (c, &ts) in slice.iter().take(count).zip(cold.twist_share.iter()) {
        let u1 = f1 * cold.inv_count + tau * ts[0];
        let u2 = f2 * cold.inv_count + tau * ts[1];
        let e1 = u1 - c.impulse[1];
        let e2 = u2 - c.impulse[2];
        if e1.abs() + e2.abs() > 1e-12 {
            let dt = t1 * e1 + t2 * e2;
            df += dt;
            if kkt_a {
                dqa += (c.point_a - xa).cross(dt);
            }
            if kkt_b {
                dqb += (c.point_b - xb).cross(dt);
            }
        }
    }
    if df.length_squared() + dqa.length_squared() + dqb.length_squared() > 0.0 {
        if kkt_a && let Some(v) = vel.get_mut(sa) {
            v.0 -= df * ma;
            v.1 -= iia.mul_vec(dqa);
        }
        if kkt_b && let Some(v) = vel.get_mut(sb) {
            v.0 += df * mb;
            v.1 += iib.mul_vec(dqb);
        }
    }
}

/// Normal-corner assembly output for [`Face::new`].
struct NormalBuild {
    pts: [NormalPt; MAX_FACE_PTS],
    twist_share: [[f64; 2]; MAX_FACE_PTS],
    imp_t: [f64; 3],
    sum_n: f64,
    warm_wa: DVec3,
    warm_wb: DVec3,
}

#[expect(clippy::too_many_arguments, reason = "normal-row assembly helper for Face::new")]
fn build_normals(
    slice: &[PairContact],
    count: usize,
    (n, t1, t2): (DVec3, DVec3, DVec3),
    cb: DVec3,
    a: (f64, InvInertia, DVec3),
    b: (f64, InvInertia, DVec3),
    ims: f64,
    inv_h: f64,
    twists: bool,
    inv_spread: f64,
) -> NormalBuild {
    let mut pts = [NormalPt::default(); MAX_FACE_PTS];
    let mut twist_share = [[0.0; 2]; MAX_FACE_PTS];
    let (mut sum_n, mut f1, mut f2, mut tau) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
    let (mut warm_wa, mut warm_wb) = (DVec3::ZERO, DVec3::ZERO);
    for ((c, dst), ts) in slice.iter().take(count).zip(pts.iter_mut()).zip(twist_share.iter_mut()) {
        let (ja, jb) = ((c.point_a - a.2).cross(n), (c.point_b - b.2).cross(n));
        let (wa, wb) = (a.1.mul_vec(ja), b.1.mul_vec(jb));
        let kn = ims + ja.dot(wa) + jb.dot(wb);
        let bias = if c.dist < -SLOP {
            BAUMGARTE * inv_h * (-c.dist - SLOP)
        } else if c.dist > 0.0 {
            -c.dist * inv_h
        } else {
            0.0
        };
        let d = c.point_b - cb;
        let flat = d - n * d.dot(n);
        let across = n.cross(flat);
        let ln = c.impulse[0];
        *dst = NormalPt {
            ja,
            jb,
            wa,
            wb,
            mass: if kn > 0.0 { 1.0 / kn } else { 0.0 },
            bias,
            reach: flat.length(),
            imp: ln,
        };
        *ts = [across.dot(t1) * inv_spread, across.dot(t2) * inv_spread];
        sum_n += ln;
        warm_wa += wa * ln;
        warm_wb += wb * ln;
        f1 += c.impulse[1];
        f2 += c.impulse[2];
        if twists {
            tau += across.dot(t1 * c.impulse[1] + t2 * c.impulse[2]);
        }
    }
    NormalBuild { pts, twist_share, imp_t: [f1, f2, tau], sum_n, warm_wa, warm_wb }
}

/// Projects trial tangent + twist impulse `(try1, try2, try_tw)` onto the Howe–Cutkosky ellipsoidal limit surface
/// without division or square root when sticking.
#[inline(always)]
fn project_friction(try1: f64, try2: f64, try_tw: f64, fmax: f64, tmax: f64, twists: bool) -> (f64, f64, f64) {
    if fmax <= 0.0 {
        return (0.0, 0.0, 0.0);
    }
    let ff = try1 * try1 + try2 * try2;
    let f2 = fmax * fmax;
    if !twists || tmax <= 0.0 {
        if ff > f2 {
            let s = fmax / ff.sqrt();
            (try1 * s, try2 * s, 0.0)
        } else {
            (try1, try2, 0.0)
        }
    } else {
        let t2 = tmax * tmax;
        let tt = try_tw * try_tw;
        let den = f2 * t2;
        if den > 1e-200 && den < 1e200 {
            let num = ff * t2 + tt * f2;
            if num > den {
                let s = (den / num).sqrt();
                (try1 * s, try2 * s, try_tw * s)
            } else {
                (try1, try2, try_tw)
            }
        } else {
            let inv_f = 1.0 / fmax;
            let r = try_tw / tmax;
            let q = ff * (inv_f * inv_f) + r * r;
            if q > 1.0 {
                let s = 1.0 / q.sqrt();
                (try1 * s, try2 * s, try_tw * s)
            } else {
                (try1, try2, try_tw)
            }
        }
    }
}

impl Face {
    #[expect(clippy::too_many_arguments, reason = "face assembly over split pair state")]
    fn new(
        slice: &[PairContact],
        contact_start: usize,
        bodies: &[Body],
        group_of: &[Option<usize>],
        (inv_m, inv_m_gen): (&[(u32, f64, InvInertia)], u32),
        inv_h: f64,
        fixed_slot: usize,
        vel: &mut [(DVec3, DVec3)],
    ) -> Option<(Self, FaceCold)> {
        let first = slice.first()?;
        let count = slice.len().min(MAX_FACE_PTS);
        let inv_count = 1.0 / f64::from(u32::try_from(count).ok()?);
        let ea = if first.body_a == usize::MAX { usize::MAX } else { carrier_of(bodies, first.body_a) };
        let eb = carrier_of(bodies, first.body_b);
        let side = |i: usize| {
            let (m, ii) = inv_m
                .get(i)
                .filter(|&&(g, _, _)| g == inv_m_gen)
                .map_or((0.0, InvInertia::Zero), |&(_, m, ii)| (m, ii));
            (m, ii, bodies.get(i).map_or(DVec3::ZERO, |b| b.x))
        };
        let a = if ea == usize::MAX { (0.0, InvInertia::Zero, DVec3::ZERO) } else { side(ea) };
        let b = side(eb);
        if a.0 + b.0 == 0.0 || ea == eb {
            return None;
        }
        let (ma, mb) = (a.0, b.0);
        let ims = ma + mb;
        let (n, t1, t2) = (first.normal, first.t1, first.t2);

        let (mut ca, mut cb) = (DVec3::ZERO, DVec3::ZERO);
        for c in slice.iter().take(count) {
            ca += c.point_a;
            cb += c.point_b;
        }
        ca *= inv_count;
        cb *= inv_count;
        let mut spread = 0.0_f64;
        for c in slice.iter().take(count) {
            let d = c.point_b - cb;
            spread += (d - n * d.dot(n)).length_squared();
        }
        let twists = count > 1 && spread > MIN_SPREAD;
        let inv_spread = if twists { 1.0 / spread } else { 0.0 };

        let nb = build_normals(slice, count, (n, t1, t2), cb, a, b, ims, inv_h, twists, inv_spread);
        let cold = FaceCold { contact_start, count, inv_count, twist_share: nb.twist_share };
        let (sa, sb) = (if ea == usize::MAX { fixed_slot } else { ea }, eb);
        let r1 = TanRow::new(t1, (ma, a.1, ca - a.2), (mb, b.1, cb - b.2));
        let r2 = TanRow::new(t2, (ma, a.1, ca - a.2), (mb, b.1, cb - b.2));
        let (tw_wa, tw_wb) = (a.1.mul_vec(n), b.1.mul_vec(n));
        let k_tw = n.dot(tw_wa) + n.dot(tw_wb);
        let tw_mass = if twists && k_tw > 0.0 { 1.0 / k_tw } else { 0.0 };

        let [f1, f2, tau] = nb.imp_t;
        if nb.sum_n != 0.0 || f1 != 0.0 || f2 != 0.0 || tau != 0.0 {
            let lin = n * nb.sum_n + t1 * f1 + t2 * f2;
            let kkt_a = ea != usize::MAX && group_of.get(ea).copied().flatten().is_some();
            let kkt_b = group_of.get(eb).copied().flatten().is_some();
            if ea != usize::MAX
                && !kkt_a
                && let Some(v) = vel.get_mut(sa)
            {
                v.0 -= lin * ma;
                v.1 -= nb.warm_wa + r1.wa * f1 + r2.wa * f2 + tw_wa * tau;
            }
            if !kkt_b && let Some(v) = vel.get_mut(sb) {
                v.0 += lin * mb;
                v.1 += nb.warm_wb + r1.wb * f1 + r2.wb * f2 + tw_wb * tau;
            }
            if (kkt_a || kkt_b) && (f1 != 0.0 || f2 != 0.0 || tau != 0.0) {
                reconcile_warm_kkt(
                    slice,
                    count,
                    &cold,
                    nb.imp_t,
                    (t1, t2),
                    (kkt_a, sa, ma, a.1, a.2),
                    (kkt_b, sb, mb, b.1, b.2),
                    vel,
                );
            }
        }

        let face = Self {
            sa,
            sb,
            count,
            ma,
            mb,
            ims,
            n,
            t1,
            t2,
            friction: first.friction,
            twists,
            tw_mass,
            tw_wa,
            tw_wb,
            r1,
            r2,
            imp_t: nb.imp_t,
            pts: nb.pts,
        };
        Some((face, cold))
    }

    /// One Gauss-Seidel update of all normal corners and the single CoP tangent + twist grip for this face.
    #[inline]
    fn solve_one(&mut self, vel: &mut [(DVec3, DVec3)]) -> bool {
        let (Some(&a0), Some(&b0)) = (vel.get(self.sa), vel.get(self.sb)) else { return false };
        let (mut a, mut b) = (a0, b0);
        let mut vn_lin = self.n.dot(b.0 - a.0);
        let mut sum_dn = 0.0_f64;
        let mut d_sum = 0.0_f64;
        let mut load = 0.0_f64;
        let mut moment = 0.0_f64;
        let mut moved = false;

        for pt in self.pts.iter_mut().take(self.count) {
            let vn = vn_lin + pt.jb.dot(b.1) - pt.ja.dot(a.1);
            let old_n = pt.imp;
            let new_n = (old_n + (pt.bias - vn) * pt.mass).max(0.0);
            let dn = new_n - old_n;
            if dn != 0.0 {
                pt.imp = new_n;
                vn_lin += self.ims * dn;
                sum_dn += dn;
                a.1 -= pt.wa * dn;
                b.1 += pt.wb * dn;
                d_sum += dn.abs();
                moved = true;
            }
            load += new_n;
            moment += new_n * pt.reach;
        }
        if sum_dn != 0.0 {
            a.0 -= self.n * (self.ma * sum_dn);
            b.0 += self.n * (self.mb * sum_dn);
        }

        let [old1, old2, old_tw] = self.imp_t;
        let (new1, new2, new_tw) = if load == 0.0 {
            (0.0, 0.0, 0.0)
        } else {
            let try1 = old1 - self.r1.speed(self.t1, &a, &b) * self.r1.mass;
            let try2 = old2 - self.r2.speed(self.t2, &a, &b) * self.r2.mass;
            let try_tw = if self.twists { old_tw - self.n.dot(b.1 - a.1) * self.tw_mass } else { 0.0 };
            project_friction(try1, try2, try_tw, self.friction * load, self.friction * moment, self.twists)
        };

        let (d1, d2, dtw) = (new1 - old1, new2 - old2, new_tw - old_tw);
        if d1 != 0.0 || d2 != 0.0 || dtw != 0.0 {
            self.imp_t = [new1, new2, new_tw];
            let lin = self.t1 * d1 + self.t2 * d2;
            a.0 -= lin * self.ma;
            a.1 -= self.r1.wa * d1 + self.r2.wa * d2 + self.tw_wa * dtw;
            b.0 += lin * self.mb;
            b.1 += self.r1.wb * d1 + self.r2.wb * d2 + self.tw_wb * dtw;
            d_sum += d1.abs() + d2.abs() + dtw.abs();
            moved = true;
        }
        if moved {
            if let Some(s) = vel.get_mut(self.sa) {
                *s = a;
            }
            if let Some(s) = vel.get_mut(self.sb) {
                *s = b;
            }
        }
        d_sum * self.ims > DIRTY_DV
    }
}

impl FaceCold {
    /// Spreads the solved face impulses back onto the individual `PairContact`s.
    fn write_back(&self, face: &Face, contacts: &mut [PairContact]) {
        let [f1, f2, tau] = face.imp_t;
        let Some(slice) = contacts.get_mut(self.contact_start..self.contact_start + self.count) else { return };
        for ((c, &ts), pt) in slice.iter_mut().zip(self.twist_share.iter()).zip(face.pts.iter()) {
            c.impulse = [pt.imp, f1 * self.inv_count + tau * ts[0], f2 * self.inv_count + tau * ts[1]];
        }
    }
}

/// Runs up to `max_iters` dirty-tracked Gauss-Seidel sweeps over `faces`, alternating forward and reverse order so
/// impulses traverse stacks both bottom-up and top-down.
fn run_sweeps(faces: &mut [Face], vel: &mut [(DVec3, DVec3)], fixed_slot: usize, max_iters: usize) {
    let words = (fixed_slot + 1).div_ceil(64);
    let mut active_stack = [0_u64; 8];
    let mut next_stack = [0_u64; 8];
    let mut active_vec = Vec::new();
    let mut next_vec = Vec::new();
    let (active, next): (&mut [u64], &mut [u64]) = if words <= 8 {
        (active_stack.get_mut(..words).unwrap_or(&mut []), next_stack.get_mut(..words).unwrap_or(&mut []))
    } else {
        active_vec.resize(words, 0);
        next_vec.resize(words, 0);
        (&mut active_vec, &mut next_vec)
    };
    let set_bit = |bits: &mut [u64], idx: usize| {
        if idx != fixed_slot
            && let Some(w) = bits.get_mut(idx >> 6)
        {
            *w |= 1_u64 << (idx & 63);
        }
    };
    let has_bit = |bits: &[u64], idx: usize| -> bool {
        idx != fixed_slot && bits.get(idx >> 6).is_some_and(|&w| (w & (1_u64 << (idx & 63))) != 0)
    };
    let mut any = false;
    for f in faces.iter_mut() {
        if f.solve_one(vel) {
            set_bit(active, f.sa);
            set_bit(active, f.sb);
            any = true;
        }
    }
    if !any {
        return;
    }
    for iter in 1..max_iters {
        next.fill(0);
        let mut moved = false;
        if iter & 1 == 1 {
            for f in faces.iter_mut().rev() {
                if !(has_bit(active, f.sa) || has_bit(active, f.sb)) {
                    continue;
                }
                if f.solve_one(vel) {
                    set_bit(active, f.sa);
                    set_bit(active, f.sb);
                    set_bit(next, f.sa);
                    set_bit(next, f.sb);
                    moved = true;
                }
            }
        } else {
            for f in faces.iter_mut() {
                if !(has_bit(active, f.sa) || has_bit(active, f.sb)) {
                    continue;
                }
                if f.solve_one(vel) {
                    set_bit(active, f.sa);
                    set_bit(active, f.sb);
                    set_bit(next, f.sa);
                    set_bit(next, f.sb);
                    moved = true;
                }
            }
        }
        if !moved {
            break;
        }
        active.copy_from_slice(next);
    }
}

#[cfg(test)]
mod tests {
    use kn_geom::Shape;
    use kn_math::{DQuat, DVec3};

    use crate::{BodyDesc, Model, Settings, Solver};

    use super::project_friction;

    #[test]
    fn friction_ellipsoid_keeps_sticking_and_projects_sliding_onto_boundary() {
        // Strictly inside limit surface: unchanged.
        let (f1, f2, tw) = project_friction(3.0, 4.0, 0.5, 10.0, 2.0, true);
        assert_eq!((f1, f2, tw), (3.0, 4.0, 0.5));
        // Outside limit surface: projected radially onto `(f1²+f2²)/fmax² + tw²/tmax² = 1`.
        let (f1, f2, tw) = project_friction(12.0, 9.0, 3.0, 10.0, 2.0, true);
        let q = (f1 * f1 + f2 * f2) / (10.0 * 10.0) + (tw * tw) / (2.0 * 2.0);
        assert!((q - 1.0).abs() < 1e-12, "projected point not on ellipsoid: q={q}");
        // Non-twisting face drops twist and clamps 2D disk.
        let (f1, f2, tw) = project_friction(8.0, 6.0, 5.0, 5.0, 0.0, false);
        assert_eq!(tw, 0.0);
        assert!((f1.hypot(f2) - 5.0).abs() < 1e-12);
    }

    #[test]
    fn spinning_cube_on_ground_is_stopped_by_face_twist_friction() {
        let mut model = Model::default();
        let half = DVec3::splat(0.15);
        let mass = 18.9;
        let inertia = DVec3::splat(mass * (0.3 * 0.3 + 0.3 * 0.3) / 6.0);
        // Fixed floor box + loose spinning cube sitting on it.
        model.bodies.push(BodyDesc {
            mass: 0.0,
            inertia: DVec3::ZERO,
            position: DVec3::new(0.0, -0.5, 0.0),
            rotation: DQuat::IDENTITY,
            velocity: DVec3::ZERO,
            angular_velocity: DVec3::ZERO,
            shape: Shape::Box { half_extents: DVec3::new(10.0, 0.5, 10.0) },
            friction: 0.6,
            group: 0,
            fixed: true,
            collides: true,
        });
        model.bodies.push(BodyDesc {
            mass,
            inertia,
            position: DVec3::new(0.0, 0.15, 0.0),
            rotation: DQuat::IDENTITY,
            velocity: DVec3::ZERO,
            angular_velocity: DVec3::new(0.0, 4.0, 0.0),
            shape: Shape::Box { half_extents: half },
            friction: 0.6,
            group: 0,
            fixed: false,
            collides: true,
        });
        let mut solver = Solver::new(&model, Settings::default());
        for _ in 0..240 {
            solver.step();
        }
        let (_, w) = solver.body_velocity(1);
        assert!(w.y.abs() < 0.05, "twist friction should stop spinning cube, got wy={}", w.y);
    }
}
