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

/// What a merged body and all the cargo riding on it weigh, in the carrier's axes about the carrier's centre: fixed
/// from one merge or split to the next, so the load on the body's patch is read off the carrier's motion alone.
#[derive(Clone, Copy, Debug)]
struct Pile {
    mass: f64,
    /// First moment, kg·m.
    moment: DVec3,
    inertia: DMat3,
}

/// Persistent P5 cargo-merging state inside `Solver`.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct CargoState {
    still: Vec<f64>,
    pub merged: Vec<MergedCargo>,
    since: u32,
    pub merges: u64,
    pub splits: u64,
    /// By merged body: its pile. Empty when out of date, and in no save: made again from the bodies.
    #[serde(skip)]
    piles: Vec<Pile>,
    /// Scratch: each body's place in `merged`, and which merged bodies split this step.
    slot_of: Vec<usize>,
    cut: Vec<bool>,
    /// The pushes put on merged bodies for the coming step, and, while it is checked, what each patch has to hold of them.
    pushes: Vec<(usize, DVec3, DVec3)>,
    #[serde(skip)]
    borne: Vec<(DVec3, DVec3)>,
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
            self.pushes.clear();
            return;
        }
        self.gather_pushes(bodies.len());
        if self.piles.len() != self.merged.len() {
            self.pile_up(bodies);
        }
        if self.evaluate_cuts(bodies, g, h) {
            self.spread_cuts(bodies.len());
            self.apply_cuts(bodies);
            self.rebuild_carriers(bodies);
        }
    }

    /// Notes a push on merged body `body` for the coming step: `force` and its moment about the carrier's centre, world.
    pub(crate) fn push(&mut self, body: usize, force: DVec3, moment: DVec3) {
        self.pushes.push((body, force, moment));
    }

    /// Sums the step's pushes on each merged body and all that rides on it, top down, as `pile_up` sums their masses.
    fn gather_pushes(&mut self, bodies: usize) {
        self.borne.clear();
        if self.pushes.is_empty() {
            return;
        }
        self.index(bodies);
        self.borne.resize(self.merged.len(), (DVec3::ZERO, DVec3::ZERO));
        for (body, force, moment) in self.pushes.drain(..) {
            if let Some(b) = self.slot_of.get(body).and_then(|&s| self.borne.get_mut(s)) {
                (b.0, b.1) = (b.0 + force, b.1 + moment);
            }
        }
        for idx in (0..self.merged.len()).rev() {
            let under = self.merged.get(idx).and_then(|m| self.slot_of.get(m.support)).filter(|&&under| under < idx);
            if let (Some(&under), Some(&(force, moment))) = (under, self.borne.get(idx))
                && let Some(b) = self.borne.get_mut(under)
            {
                (b.0, b.1) = (b.0 + force, b.1 + moment);
            }
        }
    }

    /// Each body's place among the merged ones.
    fn index(&mut self, bodies: usize) {
        self.slot_of.clear();
        self.slot_of.resize(bodies, usize::MAX);
        for (idx, m) in self.merged.iter().enumerate() {
            if let Some(s) = self.slot_of.get_mut(m.body) {
                *s = idx;
            }
        }
    }

    /// Weighs each merged body with all that rides on it, top down: a support is merged before what it holds, so
    /// a pile is whole by the time it is added to the one under it.
    fn pile_up(&mut self, bodies: &[Body]) {
        self.index(bodies.len());
        self.piles.clear();
        self.piles.extend(self.merged.iter().map(|m| {
            let (mass, inertia) = bodies.get(m.body).map_or((0.0, DMat3::ZERO), |b| (b.mass, b.inertia));
            let (moment, inertia) = about_carrier(m, mass, inertia);
            Pile { mass, moment, inertia }
        }));
        for idx in (0..self.merged.len()).rev() {
            let under = self.merged.get(idx).and_then(|m| self.slot_of.get(m.support)).filter(|&&under| under < idx);
            if let (Some(&under), Some(&top)) = (under, self.piles.get(idx))
                && let Some(p) = self.piles.get_mut(under)
            {
                p.mass += top.mass;
                p.moment += top.moment;
                p.inertia += top.inertia;
            }
        }
    }

    /// Marks each merged body whose patch can no longer hold its pile's load; whether any is.
    ///
    /// A carrier's centre accelerating at `a` and turning at `α` and `ω` gives a pile of mass `m`, first moment `s` and
    /// inertia `J` about that centre the force `F = m (a − g) + α × s + ω × (ω × s)` and the moment about it
    /// `s × (a − g) + J α + ω × J ω` (Newton–Euler for a rigid part: Featherstone, *Rigid Body Dynamics Algorithms*,
    /// 2008, section 2.14), all in the carrier's axes, where `m`, `s`, `J` and the patches stand still. The patch gives what of
    /// them the pushes put on the pile do not.
    fn evaluate_cuts(&mut self, bodies: &[Body], g: DVec3, h: f64) -> bool {
        self.cut.clear();
        self.cut.resize(self.merged.len(), false);
        let mut any_cut = false;
        let alpha_ema = (h / REACT_TIME).min(1.0);
        let mut on: Option<(usize, [DVec3; 3])> = None;
        for (idx, ((m, pile), cut)) in self.merged.iter_mut().zip(&self.piles).zip(&mut self.cut).enumerate() {
            if m.fresh {
                m.fresh = false;
                continue;
            }
            let [a, alpha, w] = match on {
                Some((carrier, motion)) if carrier == m.carrier => motion,
                _ => {
                    let Some(car) = bodies.get(m.carrier) else { continue };
                    let back = DMat3::from_quat(car.q).transpose();
                    let motion =
                        [back * ((car.v - car.prev_v) / h - g), back * ((car.w - car.prev_w) / h), back * car.w];
                    on = Some((m.carrier, motion));
                    motion
                }
            };
            let mut f = a * pile.mass + alpha.cross(pile.moment) + w.cross(w.cross(pile.moment));
            let mut mom = pile.moment.cross(a) + pile.inertia * alpha + w.cross(pile.inertia * w);
            if let (Some(&(force, moment)), Some(car)) = (self.borne.get(idx), bodies.get(m.carrier)) {
                let back = car.q.conjugate();
                (f, mom) = (f - back * force, mom - back * moment);
            }
            mom -= m.patch_local.cross(f);
            let n_dir = m.normal_local;
            let normal_push = f.dot(n_dir);
            if normal_push <= 0.0 {
                *cut = true;
                any_cut = true;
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
            if ratio > BLOW_MARGIN || m.share > SHEAR_MARGIN || m.rock > pile.mass * ROCK_SPEED {
                *cut = true;
                any_cut = true;
            }
        }
        any_cut
    }

    /// What rides on a body that splits splits too, bottom up.
    fn spread_cuts(&mut self, bodies: usize) {
        self.index(bodies);
        for (idx, m) in self.merged.iter().enumerate() {
            let under = self.slot_of.get(m.support).and_then(|&s| self.cut.get(s)).copied().unwrap_or(false);
            if under && let Some(c) = self.cut.get_mut(idx) {
                *c = true;
            }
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
    /// it holds, which `pile_up` relies on).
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
        if contacts.is_empty() {
            // Nothing rests on anything it has not merged with: no body is timed.
            self.still.fill(0.0);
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
    pub(crate) fn rebuild_carriers(&mut self, bodies: &mut [Body]) {
        self.piles.clear();
        for b in bodies.iter_mut() {
            b.extra_mass = 0.0;
            b.extra_moment = DVec3::ZERO;
            b.extra_inertia = DMat3::ZERO;
        }
        for m in &self.merged {
            let Some((mass, inertia)) = bodies.get(m.body).map(|b| (b.mass, b.inertia)) else { continue };
            let Some(car) = bodies.get_mut(m.carrier) else { continue };
            let (moment, inertia) = about_carrier(m, mass, inertia);
            car.extra_mass += mass;
            car.extra_moment += moment;
            car.extra_inertia += inertia;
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

/// A merged body's first moment and inertia about its carrier's centre, in the carrier's axes, by the parallel-axis
/// theorem from its `mass` and its own `inertia`.
fn about_carrier(m: &MergedCargo, mass: f64, inertia: DMat3) -> (DVec3, DMat3) {
    let r = DMat3::from_quat(m.local_rot);
    let o = m.local_pos;
    let shift = DMat3::from_diagonal(DVec3::splat(o.length_squared())) - outer(o, o);
    (o * mass, r * inertia * r.transpose() + shift * mass)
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

#[cfg(test)]
mod tests;
