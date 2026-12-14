//! Moving-body-to-moving-body contacts and loose-body solving (P4.3): deterministic sweep-and-prune broad phase,
//! `parry3d-f64` multi-point contact manifolds, and warm-started sequential-impulse velocity solving coupled
//! bidirectionally with the sparse KKT articulated solver.

use kn_geom::{Shape, SharedShape, collider};
use kn_math::{DMat3, DVec3, det};
use parry3d_f64::math::Pose as PPose;
use parry3d_f64::query::{ContactManifold, DefaultQueryDispatcher, PersistentQueryDispatcher};

use crate::body::Body;
use crate::model::Settings;
use crate::rows::Surface;

/// Velocity PGS sweeps per step for dynamic pair contacts and loose bodies.
const PGS_ITERS: usize = 12;
/// Position Baumgarte factor (fraction of penetration removed per step) and slop, m.
const BAUMGARTE: f64 = 0.25;
const SLOP: f64 = 5e-4;
/// Distance within which a previous tick's contact point is matched for warm starting, m.
const WARM_MATCH: f64 = 0.015;
/// Stillness thresholds for loose-body sleeping.
const SLEEP_V: f64 = 0.02;
const SLEEP_W: f64 = 0.05;
const SLEEP_TIME: f64 = 0.5;

/// One dynamic contact point between two moving bodies (or a loose body and a static surface when `body_a == usize::MAX`).
#[derive(Clone, Copy, Debug)]
pub(crate) struct PairContact {
    /// First body index (`usize::MAX` for static surface).
    pub body_a: usize,
    /// Second body index (always a moving body).
    pub body_b: usize,
    /// Contact point on `a` (world), m.
    pub point_a: DVec3,
    /// Contact point on `b` (world), m.
    pub point_b: DVec3,
    /// Unit normal from `a` toward `b`.
    pub normal: DVec3,
    /// Orthonormal tangent directions.
    pub t1: DVec3,
    pub t2: DVec3,
    /// Signed separation (`< 0` penetrating, `> 0` speculative gap), m.
    pub dist: f64,
    /// Combined Coulomb friction `√(μ_a μ_b)`.
    pub friction: f64,
    /// Accumulated 3D impulse `[normal, t1, t2]`, N·s, acting on `b` (opposite on `a`).
    pub impulse: [f64; 3],
}

/// Persistent state for moving-body contacts and loose bodies.
#[derive(Clone)]
pub(crate) struct PairState {
    /// Whether any dynamic pair can ever collide (false on crane-only scenes -> zero overhead).
    pub active: bool,
    /// When every non-zero-group moving body shares one group, two non-zero bodies can never collide.
    single_group: bool,
    /// Pre-built parry colliders per `[body][piece]`.
    colliders: Vec<Vec<SharedShape>>,
    /// Sorted body pairs connected by a joint (never collide).
    jointed: Vec<(usize, usize)>,
    /// Active contacts this tick, sorted by `(body_a, body_b)`.
    pub contacts: Vec<PairContact>,
    /// Previous tick's contacts reused without reallocating.
    old_contacts: Vec<PairContact>,
    /// Last tick's net reaction impulses `(force, torque)` to feed into KKT articulated bodies.
    pub kkt_impulses: Vec<(DVec3, DVec3)>,
    kkt_nonzero: bool,
    /// Reusable broad-phase AABB scratch buffers (`boxes` for group-0 or all, `grp_boxes` when `single_group`).
    boxes: Vec<(usize, DVec3, DVec3)>,
    grp_boxes: Vec<(usize, DVec3, DVec3)>,
    /// Reusable candidate pair scratch buffer.
    pairs_buf: Vec<(usize, usize)>,
    /// Reusable inverse-mass scratch buffer for PGS.
    inv_m: Vec<(f64, DMat3)>,
    /// Reusable per-contact constants for PGS, one a contact (`Prep`).
    prep: Vec<Prep>,
    /// Reusable narrow-phase manifold scratch buffer.
    manifolds: Vec<ContactManifold<(), ()>>,
}

impl core::fmt::Debug for PairState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("PairState").field("active", &self.active).field("contacts", &self.contacts.len()).finish()
    }
}

/// Deterministic orthonormal tangent pair for unit normal `n`.
fn tangents(n: DVec3) -> (DVec3, DVec3) {
    let ref_v = if n.y.abs() < 0.9 { DVec3::Y } else { DVec3::X };
    let t1 = ref_v.cross(n).normalize_or_zero();
    let t2 = n.cross(t1);
    (t1, t2)
}

/// Effective carrier body index (itself unless merged as P5 cargo onto a carrier).
fn carrier_of(bodies: &[Body], idx: usize) -> usize {
    bodies.get(idx).and_then(|b| b.merged_into).unwrap_or(idx)
}

/// O(1) tight world-space AABB `(min, max)` of body `b` expanded by `grow` from its precomputed local AABB.
fn body_aabb(b: &Body, grow: f64) -> Option<(DVec3, DVec3)> {
    if b.pieces.is_empty() {
        return None;
    }
    let r = DMat3::from_quat(b.q);
    let c = b.x + r * b.local_center;
    let h = b.local_half;
    let ext = DVec3::new(
        r.x_axis.x.abs() * h.x + r.y_axis.x.abs() * h.y + r.z_axis.x.abs() * h.z + grow,
        r.x_axis.y.abs() * h.x + r.y_axis.y.abs() * h.y + r.z_axis.y.abs() * h.z + grow,
        r.x_axis.z.abs() * h.x + r.y_axis.z.abs() * h.y + r.z_axis.z.abs() * h.z + grow,
    );
    Some((c - ext, c + ext))
}

impl PairState {
    /// Builds collider cache and detects whether any moving pair can collide.
    pub(crate) fn new(bodies: &[Body], jointed_pairs: &[(usize, usize)]) -> Self {
        let mut jointed: Vec<(usize, usize)> =
            jointed_pairs.iter().map(|&(a, b)| if a <= b { (a, b) } else { (b, a) }).collect();
        jointed.sort_unstable();
        jointed.dedup();
        let colliders: Vec<Vec<SharedShape>> =
            bodies.iter().map(|b| b.pieces.iter().map(|p| collider(&p.shape)).collect()).collect();
        let mut active = false;
        'outer: for (i, a) in bodies.iter().enumerate() {
            if a.fixed || a.pieces.is_empty() {
                continue;
            }
            for (j, b) in bodies.iter().enumerate().skip(i + 1) {
                if b.fixed || b.pieces.is_empty() {
                    continue;
                }
                if a.group != 0 && a.group == b.group {
                    continue;
                }
                if jointed.binary_search(&(i, j)).is_ok() {
                    continue;
                }
                active = true;
                break 'outer;
            }
        }
        let mut seen_group: Option<u32> = None;
        let mut single_group = true;
        for b in bodies {
            if b.fixed || b.pieces.is_empty() || b.group == 0 {
                continue;
            }
            match seen_group {
                None => seen_group = Some(b.group),
                Some(g) if g != b.group => {
                    single_group = false;
                    break;
                }
                _ => {}
            }
        }
        Self {
            active,
            single_group,
            colliders,
            jointed,
            contacts: Vec::new(),
            old_contacts: Vec::new(),
            kkt_impulses: vec![(DVec3::ZERO, DVec3::ZERO); bodies.len()],
            kkt_nonzero: false,
            boxes: Vec::new(),
            grp_boxes: Vec::new(),
            pairs_buf: Vec::new(),
            inv_m: Vec::new(),
            prep: Vec::new(),
            manifolds: Vec::new(),
        }
    }

    /// Registers a dynamically added loose body with the pair-contact state.
    pub(crate) fn add_body(&mut self, existing: &[Body], new_body: &Body) {
        self.colliders.push(new_body.pieces.iter().map(|p| collider(&p.shape)).collect());
        self.kkt_impulses.push((DVec3::ZERO, DVec3::ZERO));
        if new_body.fixed || new_body.pieces.is_empty() {
            return;
        }
        for b in existing {
            if b.fixed || b.pieces.is_empty() {
                continue;
            }
            if new_body.group == 0 || b.group == 0 || new_body.group != b.group {
                self.active = true;
            }
            if new_body.group != 0 && b.group != 0 && new_body.group != b.group {
                self.single_group = false;
            }
        }
    }

    /// Detects all moving-body-to-moving-body contacts and loose-body ground contacts, warm-starting from last tick.
    pub(crate) fn detect(&mut self, bodies: &[Body], group_of: &[Option<usize>], surfaces: &[Surface], s: &Settings) {
        core::mem::swap(&mut self.contacts, &mut self.old_contacts);
        self.contacts.clear();
        let h = s.step;
        let margin = s.margin;
        let mut has_unmerged_loose = false;
        for (bi, b) in bodies.iter().enumerate() {
            if b.fixed || b.merged_into.is_some() || group_of.get(bi).copied().flatten().is_some() {
                continue;
            }
            has_unmerged_loose = true;
            if !b.asleep {
                collect_loose_ground(bi, b, surfaces, margin, h, &self.old_contacts, &mut self.contacts);
            }
        }
        if !self.active {
            return;
        }
        // Fast path: if every loose body is merged, only check whether two distinct articulated bodies can collide.
        self.fill_broad_pairs(bodies, group_of, has_unmerged_loose, margin, h);
        if self.pairs_buf.is_empty() {
            return;
        }
        let mut manifolds = core::mem::take(&mut self.manifolds);
        for idx in 0..self.pairs_buf.len() {
            let Some(&(a, b)) = self.pairs_buf.get(idx) else { continue };
            self.collide_pair(a, b, bodies, margin, &mut manifolds);
        }
        self.manifolds = manifolds;
    }

    fn fill_broad_pairs(
        &mut self,
        bodies: &[Body],
        group_of: &[Option<usize>],
        has_unmerged_loose: bool,
        margin: f64,
        h: f64,
    ) {
        self.boxes.clear();
        self.grp_boxes.clear();
        self.pairs_buf.clear();
        for (i, b) in bodies.iter().enumerate() {
            if b.fixed || b.pieces.is_empty() {
                continue;
            }
            if !has_unmerged_loose && b.merged_into.is_some() {
                continue;
            }
            let grow = margin + h * (b.v.length() + b.w.length() * b.reach());
            if let Some((lo, hi)) = body_aabb(b, grow) {
                if self.single_group && b.group != 0 {
                    self.grp_boxes.push((i, lo, hi));
                } else {
                    self.boxes.push((i, lo, hi));
                }
            }
        }
        self.boxes.sort_by(|x, y| x.1.x.total_cmp(&y.1.x).then_with(|| x.0.cmp(&y.0)));
        for idx in 0..self.boxes.len() {
            let Some(&(ia, lo_a, hi_a)) = self.boxes.get(idx) else { continue };
            for &(ib, lo_b, hi_b) in self.boxes.iter().skip(idx + 1) {
                if lo_b.x > hi_a.x {
                    break;
                }
                if lo_b.y > hi_a.y || hi_b.y < lo_a.y || lo_b.z > hi_a.z || hi_b.z < lo_a.z {
                    continue;
                }
                let (a, b) = if ia < ib { (ia, ib) } else { (ib, ia) };
                if self.pair_eligible(a, b, bodies, group_of) {
                    self.pairs_buf.push((a, b));
                }
            }
        }
        if self.single_group && !self.boxes.is_empty() && !self.grp_boxes.is_empty() {
            self.grp_boxes.sort_by(|x, y| x.1.x.total_cmp(&y.1.x).then_with(|| x.0.cmp(&y.0)));
            let mut g_start = 0_usize;
            for &(ia, lo_a, hi_a) in &self.boxes {
                while g_start < self.grp_boxes.len() && self.grp_boxes.get(g_start).is_some_and(|g| g.2.x < lo_a.x) {
                    g_start += 1;
                }
                for &(ib, lo_b, hi_b) in self.grp_boxes.iter().skip(g_start) {
                    if lo_b.x > hi_a.x {
                        break;
                    }
                    if hi_b.x < lo_a.x || lo_b.y > hi_a.y || hi_b.y < lo_a.y || lo_b.z > hi_a.z || hi_b.z < lo_a.z {
                        continue;
                    }
                    let (a, b) = if ia < ib { (ia, ib) } else { (ib, ia) };
                    if self.pair_eligible(a, b, bodies, group_of) {
                        self.pairs_buf.push((a, b));
                    }
                }
            }
        }
        self.pairs_buf.sort_unstable();
    }

    fn pair_eligible(&self, a: usize, b: usize, bodies: &[Body], group_of: &[Option<usize>]) -> bool {
        let (Some(ba), Some(bb)) = (bodies.get(a), bodies.get(b)) else { return false };
        if ba.asleep && bb.asleep {
            return false;
        }
        // Two bodies welded into the same rigid carrier never collide with each other.
        let (ca, cb) = (carrier_of(bodies, a), carrier_of(bodies, b));
        if ca == cb {
            return false;
        }
        // Only check merged bodies against unmerged loose bodies (not against other articulated parts).
        if (ba.merged_into.is_some() && group_of.get(b).copied().flatten().is_some())
            || (bb.merged_into.is_some() && group_of.get(a).copied().flatten().is_some())
        {
            return false;
        }
        if ba.group != 0 && ba.group == bb.group {
            return false;
        }
        self.jointed.binary_search(&(a, b)).is_err()
    }

    fn collide_pair(
        &mut self,
        a: usize,
        b: usize,
        bodies: &[Body],
        margin: f64,
        manifolds: &mut Vec<ContactManifold<(), ()>>,
    ) {
        let (Some(ba), Some(bb)) = (bodies.get(a), bodies.get(b)) else { return };
        // Quick body-vs-body sphere reject before iterating pieces (crucial for large welded crane composites).
        let body_lim = ba.bound_radius + bb.bound_radius + margin;
        if (ba.x - bb.x).length_squared() > body_lim * body_lim {
            return;
        }
        let (Some(ca), Some(cb)) = (self.colliders.get(a), self.colliders.get(b)) else { return };
        let disp = DefaultQueryDispatcher;
        for (pi, pa) in ba.pieces.iter().enumerate() {
            let Some(sa) = ca.get(pi) else { continue };
            let pos_a = ba.x + ba.q * pa.at;
            let pa_body_lim = pa.radius + bb.bound_radius + margin;
            if (pos_a - bb.x).length_squared() > pa_body_lim * pa_body_lim {
                continue;
            }
            let pose_a = PPose::from_parts(pos_a, ba.q * pa.rot);
            for (pj, pb) in bb.pieces.iter().enumerate() {
                let Some(sb) = cb.get(pj) else { continue };
                if pa.group != 0 && pa.group == pb.group {
                    continue;
                }
                let pos_b = bb.x + bb.q * pb.at;
                let pair_lim = pa.radius + pb.radius + margin;
                if (pos_a - pos_b).length_squared() > pair_lim * pair_lim {
                    continue;
                }
                let pose_b = PPose::from_parts(pos_b, bb.q * pb.rot);
                let pos12 = pose_a.inv_mul(&pose_b);
                manifolds.clear();
                if disp.contact_manifolds(&pos12, sa.as_ref(), sb.as_ref(), margin, manifolds, &mut None).is_err() {
                    continue;
                }
                let mu = det::sqrt(pa.friction * pb.friction);
                for m in manifolds.iter() {
                    let normal = (pose_a.rotation * m.local_n1).normalize_or_zero();
                    if normal.length_squared() < 0.5 {
                        continue;
                    }
                    let (t1, t2) = tangents(normal);
                    for pt in &m.points {
                        if pt.dist > margin {
                            continue;
                        }
                        let point_a = pose_a * pt.local_p1;
                        let point_b = pose_b * pt.local_p2;
                        let impulse = warm_lookup(&self.old_contacts, a, b, point_b, normal, t1, t2);
                        self.contacts.push(PairContact {
                            body_a: a,
                            body_b: b,
                            point_a,
                            point_b,
                            normal,
                            t1,
                            t2,
                            dist: pt.dist,
                            friction: mu,
                            impulse,
                        });
                    }
                }
            }
        }
    }

    /// Populates `kkt_impulses` from the current warm-started contacts so KKT assembly matches `solve()` exactly.
    pub(crate) fn sync_kkt_warm(&mut self, bodies: &[Body], group_of: &[Option<usize>]) {
        if self.contacts.is_empty() {
            if self.kkt_nonzero {
                self.kkt_impulses.fill((DVec3::ZERO, DVec3::ZERO));
                self.kkt_nonzero = false;
            }
            return;
        }
        self.kkt_impulses.fill((DVec3::ZERO, DVec3::ZERO));
        let mut any = false;
        for c in &self.contacts {
            let imp = c.normal * c.impulse[0] + c.t1 * c.impulse[1] + c.t2 * c.impulse[2];
            if imp == DVec3::ZERO {
                continue;
            }
            if c.body_a != usize::MAX {
                let ea = carrier_of(bodies, c.body_a);
                if group_of.get(ea).copied().flatten().is_some()
                    && let (Some(b), Some(slot)) = (bodies.get(ea), self.kkt_impulses.get_mut(ea))
                {
                    slot.0 -= imp;
                    slot.1 -= (c.point_a - b.x).cross(imp);
                    any = true;
                }
            }
            let eb = carrier_of(bodies, c.body_b);
            if group_of.get(eb).copied().flatten().is_some()
                && let (Some(b), Some(slot)) = (bodies.get(eb), self.kkt_impulses.get_mut(eb))
            {
                slot.0 += imp;
                slot.1 += (c.point_b - b.x).cross(imp);
                any = true;
            }
        }
        self.kkt_nonzero = any;
    }

    /// Solves all loose-body and dynamic pair contacts by warm-started PGS, updating `vel` in place and recording net
    /// pair impulses on articulated KKT bodies for bidirectional coupling.
    pub(crate) fn solve(
        &mut self,
        bodies: &mut [Body],
        group_of: &[Option<usize>],
        vel: &mut [(DVec3, DVec3)],
        h: f64,
    ) {
        self.kkt_impulses.fill((DVec3::ZERO, DVec3::ZERO));
        if self.contacts.is_empty() {
            return;
        }
        wake_touching(&self.contacts, bodies);
        self.inv_m.clear();
        self.inv_m.extend(bodies.iter().map(|b| {
            if b.fixed || b.asleep || b.merged_into.is_some() {
                (0.0, DMat3::ZERO)
            } else {
                let m = b.total_mass();
                (if m > 0.0 { 1.0 / m } else { 0.0 }, b.world_inv_inertia())
            }
        }));
        let inv_m = &self.inv_m;
        // Warm-start loose bodies (KKT bodies already received theirs during assembly).
        for c in &self.contacts {
            let imp = c.normal * c.impulse[0] + c.t1 * c.impulse[1] + c.t2 * c.impulse[2];
            if c.body_a != usize::MAX {
                let ea = carrier_of(bodies, c.body_a);
                if group_of.get(ea).copied().flatten().is_none() {
                    apply_impulse(ea, -imp, c.point_a, bodies, inv_m, vel);
                }
            }
            let eb = carrier_of(bodies, c.body_b);
            if group_of.get(eb).copied().flatten().is_none() {
                apply_impulse(eb, imp, c.point_b, bodies, inv_m, vel);
            }
        }
        let inv_h = 1.0 / h.max(1e-9);
        // What a contact's sweep reads that no sweep changes (its bodies, levers, effective masses and bias), found
        // once a step rather than once a sweep: the same arithmetic, so the same impulses bit for bit.
        self.prep.clear();
        self.prep.extend(self.contacts.iter().map(|c| prep(c, bodies, inv_m, inv_h)));
        for _ in 0..PGS_ITERS {
            for (c, p) in self.contacts.iter_mut().zip(&self.prep) {
                solve_one_contact(c, p, vel);
            }
        }
        // Record net pair-contact impulses on articulated KKT bodies for bidirectional coupling.
        for c in &self.contacts {
            let imp = c.normal * c.impulse[0] + c.t1 * c.impulse[1] + c.t2 * c.impulse[2];
            if c.body_a != usize::MAX {
                let ea = carrier_of(bodies, c.body_a);
                if group_of.get(ea).copied().flatten().is_some()
                    && let (Some(b), Some(slot)) = (bodies.get(ea), self.kkt_impulses.get_mut(ea))
                {
                    slot.0 -= imp;
                    slot.1 -= (c.point_a - b.x).cross(imp);
                }
            }
            let eb = carrier_of(bodies, c.body_b);
            if group_of.get(eb).copied().flatten().is_some()
                && let (Some(b), Some(slot)) = (bodies.get(eb), self.kkt_impulses.get_mut(eb))
            {
                slot.0 += imp;
                slot.1 += (c.point_b - b.x).cross(imp);
            }
        }
    }

    /// Updates loose-body sleeping timers.
    pub(crate) fn update_sleep(&self, bodies: &mut [Body], group_of: &[Option<usize>], h: f64, enabled: bool) {
        if !enabled {
            return;
        }
        for (i, b) in bodies.iter_mut().enumerate() {
            if b.fixed || b.merged_into.is_some() || group_of.get(i).copied().flatten().is_some() {
                continue;
            }
            if b.v.length() < SLEEP_V && b.w.length() < SLEEP_W {
                b.still += h;
                if b.still >= SLEEP_TIME {
                    b.asleep = true;
                    b.v = DVec3::ZERO;
                    b.w = DVec3::ZERO;
                }
            } else {
                b.asleep = false;
                b.still = 0.0;
            }
        }
    }
}

fn wake_touching(contacts: &[PairContact], bodies: &mut [Body]) {
    for c in contacts {
        if c.body_a == usize::MAX {
            continue;
        }
        let ea = carrier_of(bodies, c.body_a);
        let eb = carrier_of(bodies, c.body_b);
        let awake_a = bodies.get(ea).is_some_and(|b| !b.asleep);
        let awake_b = bodies.get(eb).is_some_and(|b| !b.asleep);
        if awake_a
            && !awake_b
            && let Some(b) = bodies.get_mut(eb)
        {
            b.asleep = false;
            b.still = 0.0;
        } else if awake_b
            && !awake_a
            && let Some(a) = bodies.get_mut(ea)
        {
            a.asleep = false;
            a.still = 0.0;
        }
    }
}

/// A contact's constants for a step's sweeps: its two carriers (`usize::MAX` for a static surface), their inverse
/// masses and world inverse inertias, its levers from their centres, its effective masses along the normal and the two
/// tangents, and its bias; `None` where neither side moves.
#[derive(Clone, Copy, Debug)]
struct Prep {
    ea: usize,
    eb: usize,
    ma: f64,
    iia: DMat3,
    mb: f64,
    iib: DMat3,
    ra: DVec3,
    rb: DVec3,
    kn: f64,
    kt1: f64,
    kt2: f64,
    bias: f64,
    moves: bool,
}

fn prep(c: &PairContact, bodies: &[Body], inv_m: &[(f64, DMat3)], inv_h: f64) -> Prep {
    let ea = if c.body_a == usize::MAX { usize::MAX } else { carrier_of(bodies, c.body_a) };
    let eb = carrier_of(bodies, c.body_b);
    let (ma, iia, xa) = if ea == usize::MAX {
        (0.0, DMat3::ZERO, DVec3::ZERO)
    } else {
        let (m, ii) = inv_m.get(ea).copied().unwrap_or((0.0, DMat3::ZERO));
        (m, ii, bodies.get(ea).map_or(DVec3::ZERO, |b| b.x))
    };
    let (mb, iib) = inv_m.get(eb).copied().unwrap_or((0.0, DMat3::ZERO));
    let xb = bodies.get(eb).map_or(DVec3::ZERO, |b| b.x);
    let (ra, rb) = (c.point_a - xa, c.point_b - xb);
    let bias = if c.dist < -SLOP {
        BAUMGARTE * inv_h * (-c.dist - SLOP)
    } else if c.dist > 0.0 {
        -c.dist * inv_h
    } else {
        0.0
    };
    Prep {
        ea,
        eb,
        ma,
        iia,
        mb,
        iib,
        ra,
        rb,
        kn: eff_mass(ma, iia, ra, mb, iib, rb, c.normal),
        kt1: eff_mass(ma, iia, ra, mb, iib, rb, c.t1),
        kt2: eff_mass(ma, iia, ra, mb, iib, rb, c.t2),
        bias,
        moves: ma + mb != 0.0,
    }
}

/// A body's velocity in `vel`, zero for a static surface (`usize::MAX`).
fn vel_of(vel: &[(DVec3, DVec3)], i: usize) -> (DVec3, DVec3) {
    if i == usize::MAX { (DVec3::ZERO, DVec3::ZERO) } else { vel.get(i).copied().unwrap_or((DVec3::ZERO, DVec3::ZERO)) }
}

fn solve_one_contact(c: &mut PairContact, p: &Prep, vel: &mut [(DVec3, DVec3)]) {
    if !p.moves {
        return;
    }
    let (va, wa) = vel_of(vel, p.ea);
    let (vb, wb) = vel_of(vel, p.eb);
    let vrel = (vb + wb.cross(p.rb)) - (va + wa.cross(p.ra));
    let dln = if p.kn > 0.0 { (-(vrel.dot(c.normal)) + p.bias) / p.kn } else { 0.0 };
    let new_n = (c.impulse[0] + dln).max(0.0);
    let dn = new_n - c.impulse[0];
    c.impulse[0] = new_n;
    if dn != 0.0 {
        push(p, c.normal * dn, vel);
    }
    let (va, wa) = vel_of(vel, p.ea);
    let (vb, wb) = vel_of(vel, p.eb);
    let vrel = (vb + wb.cross(p.rb)) - (va + wa.cross(p.ra));
    let try1 = c.impulse[1] + if p.kt1 > 0.0 { -vrel.dot(c.t1) / p.kt1 } else { 0.0 };
    let try2 = c.impulse[2] + if p.kt2 > 0.0 { -vrel.dot(c.t2) / p.kt2 } else { 0.0 };
    let lim = c.friction * c.impulse[0];
    let mag = det::hypot(try1, try2);
    let (new1, new2) = if mag > lim && mag > 0.0 { (try1 * lim / mag, try2 * lim / mag) } else { (try1, try2) };
    let (d1, d2) = (new1 - c.impulse[1], new2 - c.impulse[2]);
    c.impulse[1] = new1;
    c.impulse[2] = new2;
    if d1 != 0.0 || d2 != 0.0 {
        push(p, c.t1 * d1 + c.t2 * d2, vel);
    }
}

/// Impulse `imp` on the contact's `b` side and its opposite on `a`.
fn push(p: &Prep, imp: DVec3, vel: &mut [(DVec3, DVec3)]) {
    if p.ea != usize::MAX
        && p.ma != 0.0
        && let Some(v) = vel.get_mut(p.ea)
    {
        v.0 += -imp * p.ma;
        v.1 += p.iia * p.ra.cross(-imp);
    }
    if p.mb != 0.0
        && let Some(v) = vel.get_mut(p.eb)
    {
        v.0 += imp * p.mb;
        v.1 += p.iib * p.rb.cross(imp);
    }
}

fn eff_mass(ma: f64, iia: DMat3, ra: DVec3, mb: f64, iib: DMat3, rb: DVec3, dir: DVec3) -> f64 {
    let ca = ra.cross(dir);
    let cb = rb.cross(dir);
    ma + mb + ca.dot(iia * ca) + cb.dot(iib * cb)
}

fn apply_impulse(
    idx: usize,
    imp: DVec3,
    point: DVec3,
    bodies: &[Body],
    inv_m: &[(f64, DMat3)],
    vel: &mut [(DVec3, DVec3)],
) {
    let (Some(&(m, ii)), Some(b), Some(v)) = (inv_m.get(idx), bodies.get(idx), vel.get_mut(idx)) else { return };
    if m == 0.0 {
        return;
    }
    v.0 += imp * m;
    v.1 += ii * (point - b.x).cross(imp);
}

fn warm_lookup(old: &[PairContact], a: usize, b: usize, point_b: DVec3, n: DVec3, t1: DVec3, t2: DVec3) -> [f64; 3] {
    let start = old.partition_point(|c| (c.body_a, c.body_b) < (a, b));
    let mut best = None;
    let mut best_d2 = WARM_MATCH * WARM_MATCH;
    for c in old.iter().skip(start) {
        if c.body_a != a || c.body_b != b {
            break;
        }
        let d2 = (c.point_b - point_b).length_squared();
        if d2 < best_d2 {
            best_d2 = d2;
            best = Some(*c);
        }
    }
    let Some(prev) = best else { return [0.0; 3] };
    let imp = prev.normal * prev.impulse[0] + prev.t1 * prev.impulse[1] + prev.t2 * prev.impulse[2];
    [imp.dot(n).max(0.0), imp.dot(t1), imp.dot(t2)]
}

/// Static upward-surface contacts for a loose body `bi`.
fn collect_loose_ground(
    bi: usize,
    b: &Body,
    surfaces: &[Surface],
    margin: f64,
    h: f64,
    old: &[PairContact],
    out: &mut Vec<PairContact>,
) {
    let (t1, t2) = (DVec3::X, DVec3::Z);
    for p in &b.pieces {
        let at = b.x + b.q * p.at;
        let rot = b.q * p.rot;
        let pts = piece_ground_points(p.shape, at, rot);
        for pt in pts {
            let closing = (-b.point_velocity(pt).y * h).max(0.0);
            for s in surfaces {
                if pt.x < s.min[0] || pt.x > s.max[0] || pt.z < s.min[1] || pt.z > s.max[1] {
                    continue;
                }
                let dist = pt.y - s.top;
                if dist > margin + closing {
                    continue;
                }
                let mu = det::sqrt(p.friction * s.friction);
                let impulse = warm_lookup(old, usize::MAX, bi, pt, DVec3::Y, t1, t2);
                out.push(PairContact {
                    body_a: usize::MAX,
                    body_b: bi,
                    point_a: DVec3::new(pt.x, s.top, pt.z),
                    point_b: pt,
                    normal: DVec3::Y,
                    t1,
                    t2,
                    dist,
                    friction: mu,
                    impulse,
                });
            }
        }
    }
}

fn piece_ground_points(shape: Shape, at: DVec3, rot: kn_math::DQuat) -> Vec<DVec3> {
    match shape {
        Shape::Box { half_extents: e } => (0..8_usize)
            .map(|i| {
                let s = |bit: usize| if i & bit == 0 { -1.0 } else { 1.0 };
                at + rot * DVec3::new(s(1) * e.x, s(2) * e.y, s(4) * e.z)
            })
            .collect(),
        Shape::Sphere { radius } => vec![at - DVec3::Y * radius.value()],
        Shape::Capsule { half_length, radius } => {
            let ax = rot * DVec3::X;
            vec![
                at - ax * half_length.value() - DVec3::Y * radius.value(),
                at + ax * half_length.value() - DVec3::Y * radius.value(),
            ]
        }
        Shape::Cylinder { half_length, radius } => {
            let ax = rot * DVec3::X;
            let down = -DVec3::Y + ax * ax.y;
            if down.length() > 1e-3 {
                let d = down.normalize() * radius.value();
                vec![at - ax * half_length.value() + d, at + ax * half_length.value() + d]
            } else {
                let u = ax.any_orthonormal_vector();
                let v = ax.cross(u);
                let mut pts = Vec::with_capacity(8);
                for s in [-1.0, 1.0] {
                    let c = at + ax * (s * half_length.value());
                    for d in [u, v, -u, -v] {
                        pts.push(c + d * radius.value());
                    }
                }
                pts
            }
        }
    }
}
