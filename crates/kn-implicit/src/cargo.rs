//! Dynamic cargo merging (P5) inside `kn-implicit`: resting loose bodies riding on an articulated carrier (or on
//! already-merged cargo stacked on one) merge into the carrier's exact 6×6 spatial inertia (`Body::extra_mass`,
//! `extra_moment`, `extra_inertia`) and split back to full pair-contact detail the instant their exact Newton-Euler
//! contact force leaves what the contact patch can hold (Coevoet, Benchekroun & Kry, *ACM TOG* 36(4), 2017).

use kn_math::{DMat3, DQuat, DVec3, det};

use crate::body::{Body, outer};
use crate::pair::PairContact;

/// Steps between merge scans (splits are checked every step).
const SCAN_EVERY: u32 = 8;
/// Stillness duration before merging, s.
const SETTLE_TIME: f64 = 0.25;
/// Slide speed threshold relative to support, m/s.
const SLIDE_LIMIT: f64 = 0.03;
/// Spin threshold relative to support, rad/s (also capped by `SLIDE_LIMIT / reach`).
const SPIN_LIMIT: f64 = 0.15;
/// Sustained shear fraction of `μ N` averaged over `REACT_TIME`.
const SHEAR_MARGIN: f64 = 0.8;
const REACT_TIME: f64 = 0.02;
/// Immediate blow shear fraction of `μ N`.
const BLOW_MARGIN: f64 = 1.5;
/// Tipping/twist impulse threshold (equivalent to `SLIDE_LIMIT` = 3 cm/s at patch edge, matching `kn-physics`).
const ROCK_SPEED: f64 = SLIDE_LIMIT;
/// Patch twist lever share of `μ N * reach` (Johnson, *Contact Mechanics*, 1985, section 5.6).
const TWIST: f64 = 2.0 / 3.0;
/// Minimum upward normal cosine (~30°).
const MIN_UP_COS: f64 = 0.866;
/// Minimum patch half-width (m) required to merge (rejects unstable edge/point balances).
const NARROWEST: f64 = 0.01;

/// One merged cargo body riding rigidly on `carrier`.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct MergedCargo {
    pub body: usize,
    pub carrier: usize,
    pub support: usize,
    /// Cargo pose in carrier's body frame.
    pub local_pos: DVec3,
    pub local_rot: DQuat,
    /// Contact patch centre and unit normal (from support into cargo) in carrier's body frame.
    pub patch_local: DVec3,
    pub normal_local: DVec3,
    pub mu: f64,
    pub reach: f64,
    /// Rolling average shear / (μ N).
    pub share: f64,
    /// Accumulated tipping/twist excess impulse, N·s.
    pub rock: f64,
    /// Skip checking on the very first step right after merging (carrier inertia transient).
    pub fresh: bool,
}

#[derive(Clone)]
struct SupportCandidate {
    support: usize,
    /// The carrier, when the support is one or is merged into one.
    carrier: usize,
    /// The support is a loose body, not yet merged: it times stillness only, through what holds it up.
    loose: bool,
    push: f64,
    points: Vec<DVec3>,
    normal: DVec3,
    mu: f64,
    mu_count: u32,
}

/// Persistent P5 cargo-merging state inside `Solver`.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct CargoState {
    still: Vec<f64>,
    pub merged: Vec<MergedCargo>,
    since: u32,
    pub merges: u64,
    pub splits: u64,
    slot_of: Vec<usize>,
    req_f: Vec<DVec3>,
    req_m: Vec<DVec3>,
    mass_above: Vec<f64>,
    cut: Vec<bool>,
}

impl CargoState {
    /// Splits every currently merged cargo body back to full loose detail.
    pub(crate) fn clear(&mut self, bodies: &mut [Body]) {
        if self.merged.is_empty() {
            return;
        }
        self.cut.clear();
        self.cut.resize(self.merged.len(), true);
        self.apply_cuts(bodies);
        self.rebuild_carriers(bodies);
    }

    /// Checks every merged cargo body's exact Newton-Euler support force & moment, splitting any that pull, slip, or tip.
    pub(crate) fn check(&mut self, bodies: &mut [Body], g: DVec3, h: f64) {
        if self.merged.is_empty() {
            return;
        }
        self.slot_of.clear();
        self.slot_of.resize(bodies.len(), usize::MAX);
        for (idx, m) in self.merged.iter().enumerate() {
            if let Some(s) = self.slot_of.get_mut(m.body) {
                *s = idx;
            }
        }
        accumulate_loads(
            &self.merged,
            &self.slot_of,
            bodies,
            g,
            h,
            (&mut self.req_f, &mut self.req_m, &mut self.mass_above),
        );
        let any_cut = evaluate_cuts(
            &mut self.merged,
            &self.slot_of,
            bodies,
            (&self.req_f, &self.req_m, &self.mass_above),
            h,
            &mut self.cut,
        );
        if any_cut {
            self.apply_cuts(bodies);
            self.rebuild_carriers(bodies);
        }
    }

    fn apply_cuts(&mut self, bodies: &mut [Body]) {
        let mut kept = Vec::with_capacity(self.merged.len());
        for (idx, m) in self.merged.drain(..).enumerate() {
            if self.cut.get(idx).copied().unwrap_or(false) {
                self.splits += 1;
                if let Some(car) = bodies.get(m.carrier).cloned()
                    && let Some(cb) = bodies.get_mut(m.body)
                {
                    let r = car.q * m.local_pos;
                    cb.x = car.x + r;
                    cb.q = (car.q * m.local_rot).normalize();
                    cb.v = car.v + car.w.cross(r);
                    cb.w = car.w;
                    cb.merged_into = None;
                    cb.asleep = false;
                    cb.still = 0.0;
                }
                if let Some(st) = self.still.get_mut(m.body) {
                    *st = 0.0;
                }
            } else {
                kept.push(m);
            }
        }
        self.merged = kept;
    }

    /// Scans loose bodies resting on articulated carriers (or merged cargo) and merges those still for `SETTLE_TIME`.
    ///
    /// A body's stillness is timed against the carrier it rests on, directly or through loose bodies under it, so a
    /// crate on a stack is timed from when it came to rest on the carrier, not from when the crate under it merged:
    /// it merges once what it rests on has merged, in the same scan, bottom-up (each support is merged before what
    /// it holds, which `accumulate_loads` relies on).
    pub(crate) fn scan(
        &mut self,
        bodies: &mut [Body],
        group_of: &[Option<usize>],
        contacts: &[PairContact],
        g: DVec3,
        h: f64,
    ) {
        self.since += 1;
        if self.since < SCAN_EVERY {
            return;
        }
        let dt = f64::from(self.since) * h;
        self.since = 0;
        if self.still.len() < bodies.len() {
            self.still.resize(bodies.len(), 0.0);
        }
        let up = (-g).normalize_or_zero();
        if up == DVec3::ZERO {
            return;
        }
        let mut best = find_supports(bodies, group_of, contacts, up);
        for (bi, st) in self.still.iter_mut().enumerate() {
            let still = best
                .get(bi)
                .and_then(Option::as_ref)
                .and_then(|sup| carrier_through(&best, sup))
                .and_then(|car| Some((bodies.get(bi)?, bodies.get(car)?)))
                .is_some_and(|(cb, car)| {
                    let dv = cb.v - car.point_velocity(cb.x);
                    let dw = cb.w - car.w;
                    let spin_lim = det::min(SPIN_LIMIT, SLIDE_LIMIT / cb.reach().max(1e-3));
                    dv.length() <= SLIDE_LIMIT && dw.length() <= spin_lim
                });
            *st = if still { *st + dt } else { 0.0 };
        }
        let mut any_merged = false;
        loop {
            let merged_now = self.merge_ready(bodies, &best);
            if !merged_now {
                break;
            }
            any_merged = true;
            best = find_supports(bodies, group_of, contacts, up);
        }
        if any_merged {
            self.rebuild_carriers(bodies);
        }
    }

    /// Merges every body still for `SETTLE_TIME` whose support in `best` is a carrier or merged cargo; whether any did.
    fn merge_ready(&mut self, bodies: &mut [Body], best: &[Option<SupportCandidate>]) -> bool {
        let mut any = false;
        for (bi, sup_opt) in best.iter().enumerate() {
            let Some(sup) = sup_opt else { continue };
            if sup.loose || self.still.get(bi).is_none_or(|&st| st < SETTLE_TIME) {
                continue;
            }
            let (Some(cb), Some(car)) = (bodies.get(bi), bodies.get(sup.carrier)) else { continue };
            if cb.merged_into.is_some() {
                continue;
            }
            let inv_q = car.q.inverse();
            let n_world = sup.normal.normalize_or_zero();
            let count = f64::from(u32::try_from(sup.points.len().max(1)).unwrap_or(1));
            let patch_world = sup.points.iter().copied().sum::<DVec3>() / count;
            let patch_r = patch_half_width(&sup.points, patch_world, n_world);
            if patch_r < NARROWEST {
                continue;
            }
            self.merged.push(MergedCargo {
                body: bi,
                carrier: sup.carrier,
                support: sup.support,
                local_pos: inv_q * (cb.x - car.x),
                local_rot: (inv_q * cb.q).normalize(),
                patch_local: inv_q * (patch_world - car.x),
                normal_local: (inv_q * n_world).normalize_or_zero(),
                mu: sup.mu / f64::from(sup.mu_count.max(1)),
                reach: patch_r,
                share: 0.0,
                rock: 0.0,
                fresh: true,
            });
            self.merges += 1;
            if let Some(st) = self.still.get_mut(bi) {
                *st = 0.0;
            }
            if let Some(b) = bodies.get_mut(bi) {
                b.merged_into = Some(sup.carrier);
            }
            any = true;
        }
        any
    }

    /// Recomputes each carrier's exact `extra_mass`, `extra_moment`, and `extra_inertia` from all merged cargo.
    fn rebuild_carriers(&self, bodies: &mut [Body]) {
        for b in bodies.iter_mut() {
            b.extra_mass = 0.0;
            b.extra_moment = DVec3::ZERO;
            b.extra_inertia = DMat3::ZERO;
        }
        for m in &self.merged {
            let Some((mass, inertia)) = bodies.get(m.body).map(|b| (b.mass, b.inertia)) else { continue };
            let Some(car) = bodies.get_mut(m.carrier) else { continue };
            let r_mat = DMat3::from_quat(m.local_rot);
            let rot_i = r_mat * inertia * r_mat.transpose();
            let o = m.local_pos;
            let shift = DMat3::from_diagonal(DVec3::splat(o.length_squared())) - outer(o, o);
            car.extra_mass += mass;
            car.extra_moment += o * mass;
            car.extra_inertia += rot_i + shift * mass;
        }
    }

    /// Updates every merged cargo body's pose and velocity to ride rigidly on its carrier.
    pub(crate) fn sync_poses(&self, bodies: &mut [Body]) {
        for m in &self.merged {
            let Some((cx, cq, cv, cw)) = bodies.get(m.carrier).map(|b| (b.x, b.q, b.v, b.w)) else { continue };
            if let Some(cb) = bodies.get_mut(m.body) {
                let r = cq * m.local_pos;
                cb.x = cx + r;
                cb.q = (cq * m.local_rot).normalize();
                cb.v = cv + cw.cross(r);
                cb.w = cw;
            }
        }
    }
}

fn accumulate_loads(
    merged: &[MergedCargo],
    slot_of: &[usize],
    bodies: &[Body],
    g: DVec3,
    h: f64,
    (req_f, req_m, mass_above): (&mut Vec<DVec3>, &mut Vec<DVec3>, &mut Vec<f64>),
) {
    let n = merged.len();
    req_f.clear();
    req_f.resize(n, DVec3::ZERO);
    req_m.clear();
    req_m.resize(n, DVec3::ZERO);
    mass_above.clear();
    mass_above.resize(n, 0.0);
    for idx in (0..n).rev() {
        let Some(m) = merged.get(idx).copied() else { continue };
        let (Some(car), Some(cb)) = (bodies.get(m.carrier), bodies.get(m.body)) else { continue };
        let a_car = (car.v - car.prev_v) / h;
        let alpha_car = (car.w - car.prev_w) / h;
        let r = car.q * m.local_pos;
        let a_c = a_car + alpha_car.cross(r) + car.w.cross(car.w.cross(r));
        let patch = car.x + car.q * m.patch_local;
        let com = car.x + r;
        let f_self = cb.mass * (a_c - g);
        let iw = cb.world_inertia();
        let m_self = iw * alpha_car + car.w.cross(iw * car.w) + (com - patch).cross(f_self);
        let f_tot = req_f.get(idx).copied().unwrap_or(DVec3::ZERO) + f_self;
        let m_tot = req_m.get(idx).copied().unwrap_or(DVec3::ZERO) + m_self;
        let m_tot_mass = mass_above.get(idx).copied().unwrap_or(0.0) + cb.mass;
        if let Some(slot) = req_f.get_mut(idx) {
            *slot = f_tot;
        }
        if let Some(slot) = req_m.get_mut(idx) {
            *slot = m_tot;
        }
        if let Some(slot) = mass_above.get_mut(idx) {
            *slot = m_tot_mass;
        }
        if let Some(&sup_idx) = slot_of.get(m.support)
            && sup_idx < idx
            && let Some(sup_m) = merged.get(sup_idx)
        {
            let sup_patch = car.x + car.q * sup_m.patch_local;
            if let Some(sf) = req_f.get_mut(sup_idx) {
                *sf += f_tot;
            }
            if let Some(sm) = req_m.get_mut(sup_idx) {
                *sm += m_tot + (patch - sup_patch).cross(f_tot);
            }
            if let Some(sma) = mass_above.get_mut(sup_idx) {
                *sma += m_tot_mass;
            }
        }
    }
}

fn evaluate_cuts(
    merged: &mut [MergedCargo],
    slot_of: &[usize],
    bodies: &[Body],
    (req_f, req_m, mass_above): (&[DVec3], &[DVec3], &[f64]),
    h: f64,
    cut: &mut Vec<bool>,
) -> bool {
    let n = merged.len();
    cut.clear();
    cut.resize(n, false);
    let mut any_cut = false;
    let alpha_ema = (h / REACT_TIME).min(1.0);
    for idx in 0..n {
        let Some(m) = merged.get_mut(idx) else { continue };
        if m.fresh {
            m.fresh = false;
            continue;
        }
        let Some(car) = bodies.get(m.carrier) else { continue };
        let n_dir = (car.q * m.normal_local).normalize_or_zero();
        let f = req_f.get(idx).copied().unwrap_or(DVec3::ZERO);
        let mom = req_m.get(idx).copied().unwrap_or(DVec3::ZERO);
        let carried = mass_above.get(idx).copied().unwrap_or(1.0);
        let normal_push = f.dot(n_dir);
        if normal_push <= 0.0 {
            if let Some(c) = cut.get_mut(idx) {
                *c = true;
                any_cut = true;
            }
            continue;
        }
        let shear = (f - n_dir * normal_push).length();
        let cap = (m.mu * normal_push).max(1e-9);
        let ratio = shear / cap;
        m.share += alpha_ema * (ratio - m.share);
        let twist = mom.dot(n_dir).abs();
        let tip = (mom - n_dir * mom.dot(n_dir)).length();
        let reach = m.reach.max(1e-3);
        let over_tip = tip / reach - normal_push;
        let over_twist = twist / (reach * TWIST) - cap;
        let excess = over_tip.max(over_twist);
        m.rock = if excess > 0.0 { m.rock + excess * h } else { 0.0 };
        if (ratio > BLOW_MARGIN || m.share > SHEAR_MARGIN || m.rock > carried * ROCK_SPEED)
            && let Some(c) = cut.get_mut(idx)
        {
            *c = true;
            any_cut = true;
        }
    }
    if any_cut {
        for idx in 0..n {
            if cut.get(idx).copied().unwrap_or(false) {
                continue;
            }
            if let Some(m) = merged.get(idx)
                && let Some(&sup_idx) = slot_of.get(m.support)
                && sup_idx < n
                && cut.get(sup_idx).copied().unwrap_or(false)
                && let Some(c) = cut.get_mut(idx)
            {
                *c = true;
            }
        }
    }
    any_cut
}

fn find_supports(
    bodies: &[Body],
    group_of: &[Option<usize>],
    contacts: &[PairContact],
    up: DVec3,
) -> Vec<Option<SupportCandidate>> {
    // Accumulate all manifold points per `(cargo, support)` pair so the patch centroid and convex-hull width include
    // every touching corner (even one whose instantaneous PGS normal impulse is zero on this tick).
    let mut pairs: Vec<Vec<SupportCandidate>> = vec![Vec::new(); bodies.len()];
    for c in contacts {
        if c.body_a == usize::MAX {
            continue;
        }
        for (sup_i, cargo_i, n_into_cargo, pt) in
            [(c.body_a, c.body_b, c.normal, c.point_b), (c.body_b, c.body_a, -c.normal, c.point_a)]
        {
            if n_into_cargo.dot(up) < MIN_UP_COS {
                continue;
            }
            if group_of.get(cargo_i).copied().flatten().is_some() {
                continue;
            }
            let Some(cb) = bodies.get(cargo_i) else { continue };
            if cb.fixed || cb.merged_into.is_some() {
                continue;
            }
            let Some(sb) = bodies.get(sup_i) else { continue };
            let (carrier, loose) = if group_of.get(sup_i).copied().flatten().is_some() {
                (sup_i, false)
            } else if let Some(car) = sb.merged_into {
                (car, false)
            } else if sb.fixed {
                continue;
            } else {
                (usize::MAX, true)
            };
            if let Some(list) = pairs.get_mut(cargo_i) {
                if let Some(existing) = list.iter_mut().find(|s| s.support == sup_i) {
                    existing.push += c.impulse[0];
                    existing.points.push(pt);
                    existing.normal += n_into_cargo;
                    existing.mu += c.friction;
                    existing.mu_count += 1;
                } else {
                    list.push(SupportCandidate {
                        support: sup_i,
                        carrier,
                        loose,
                        push: c.impulse[0],
                        points: vec![pt],
                        normal: n_into_cargo,
                        mu: c.friction,
                        mu_count: 1,
                    });
                }
            }
        }
    }
    // The support pressing hardest among carriers and merged cargo; failing those, among loose bodies.
    pairs
        .into_iter()
        .map(|list| {
            let pick = |loose: bool| {
                list.iter()
                    .filter(|s| s.push > 0.0 && s.loose == loose)
                    .max_by(|a, b| a.push.total_cmp(&b.push))
                    .cloned()
            };
            pick(false).or_else(|| pick(true))
        })
        .collect()
}

/// The carrier `sup` leads down to: its own, or, through loose supports, the one under the stack it rests on.
fn carrier_through(best: &[Option<SupportCandidate>], sup: &SupportCandidate) -> Option<usize> {
    let mut at = sup;
    // A chain of supports is at most every body long; a longer walk is a cycle (two bodies each under the other).
    for _ in 0..best.len() {
        if !at.loose {
            return Some(at.carrier);
        }
        at = best.get(at.support)?.as_ref()?;
    }
    None
}

/// Distance from `centre` to the nearest edge of the 2D convex hull of `points` projected onto the plane of `n`.
fn patch_half_width(points: &[DVec3], centre: DVec3, n: DVec3) -> f64 {
    if points.len() < 3 || n == DVec3::ZERO {
        return 0.0;
    }
    let ref_v = if n.y.abs() < 0.9 { DVec3::Y } else { DVec3::X };
    let t1 = ref_v.cross(n).normalize_or_zero();
    let t2 = n.cross(t1);
    let mut flat: Vec<[f64; 2]> = points.iter().map(|&p| [(p - centre).dot(t1), (p - centre).dot(t2)]).collect();
    flat.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    let mut hull: Vec<[f64; 2]> = Vec::new();
    for pass in 0..2 {
        let start = hull.len();
        let ordered: Vec<[f64; 2]> = if pass == 0 { flat.clone() } else { flat.iter().rev().copied().collect() };
        for p in ordered {
            while hull.len() >= start + 2 {
                let (Some(&a), Some(&b)) = (hull.get(hull.len() - 2), hull.last()) else { break };
                if cross(a, b, p) > 0.0 {
                    break;
                }
                hull.pop();
            }
            hull.push(p);
        }
        hull.pop();
    }
    if hull.len() < 3 {
        return 0.0;
    }
    let mut nearest = f64::INFINITY;
    for (i, &p) in hull.iter().enumerate() {
        let Some(&q) = hull.get((i + 1) % hull.len()) else { continue };
        let len = det::hypot(q[0] - p[0], q[1] - p[1]);
        if len <= 0.0 {
            return 0.0;
        }
        nearest = nearest.min(cross(p, q, [0.0, 0.0]).abs() / len);
    }
    nearest
}
