//! Moving-body-to-moving-body contacts and loose-body solving (P4.3): deterministic sweep-and-prune broad phase,
//! `parry3d-f64` multi-point contact manifolds, and warm-started sequential-impulse velocity solving coupled
//! bidirectionally with the sparse KKT articulated solver.

use kn_geom::{Shape, SharedShape, collider};
use kn_math::{DMat3, DVec3, det};
use parry3d_f64::math::Pose as PPose;
use parry3d_f64::query::{ContactManifold, DefaultQueryDispatcher, PersistentQueryDispatcher};

use crate::body::{Body, InvInertia};
use crate::model::Settings;
use crate::rows::Surface;

mod box_box;
mod colour;
mod face;
mod kept;
mod reduce;

/// Velocity PGS sweeps per 240 Hz step for dynamic pair contacts and loose bodies (symmetric forward/reverse face
/// sweeps: 8 sweeps per 240 Hz step = 32 sweeps per 60 Hz frame).
const PGS_ITERS: usize = 8;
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
    /// Indices into `kkt_impulses` currently holding non-zero reactions (avoids scanning/zeroing all bodies).
    kkt_touched: Vec<usize>,
    /// Reusable broad-phase AABB scratch buffers (`boxes` for group-0 or all, `grp_boxes` when `single_group`).
    boxes: Vec<(usize, DVec3, DVec3)>,
    grp_boxes: Vec<(usize, DVec3, DVec3)>,
    /// Per-step cached world rotation matrices `DMat3::from_quat(b.q)`, shared by broad and narrow phase.
    rot_cache: Vec<DMat3>,
    /// Reusable candidate pair scratch buffer.
    pairs_buf: Vec<(usize, usize)>,
    /// Generation-stamped inverse-mass scratch buffer `(gen, inv_mass, inv_inertia)` so untouched slots need no zeroing.
    inv_m: Vec<(u32, f64, InvInertia)>,
    inv_m_gen: u32,
    /// Reusable compact face-based PGS scratch buffers.
    face_sweeps: face::FaceSweeps,
    /// Reusable narrow-phase manifold scratch buffer.
    manifolds: Vec<ContactManifold<(), ()>>,
    /// One patch's points within the margin (on each body and their distance), and their positions and depths, from
    /// which [`reduce::keep`] picks the ones a patch keeps.
    patch: Vec<(DVec3, DVec3, f64)>,
    spots: Vec<(DVec3, f64)>,
    /// The pairs' manifolds kept this step and the last (`kept.rs`).
    kept: kept::Kept,
    old_kept: kept::Kept,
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

/// O(1) tight world-space AABB `(min, max)` of body `b` expanded by `grow` from its precomputed local AABB and
/// cached world rotation matrix `r`.
#[inline]
fn body_aabb(b: &Body, r: &DMat3, grow: f64) -> Option<(DVec3, DVec3)> {
    if b.pieces.is_empty() {
        return None;
    }
    let c = if b.local_center == DVec3::ZERO { b.x } else { b.x + *r * b.local_center };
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
            kkt_touched: Vec::new(),
            boxes: Vec::new(),
            grp_boxes: Vec::new(),
            rot_cache: vec![DMat3::IDENTITY; bodies.len()],
            pairs_buf: Vec::new(),
            inv_m: vec![(0, 0.0, InvInertia::Zero); bodies.len()],
            inv_m_gen: 0,
            face_sweeps: face::FaceSweeps::default(),
            manifolds: Vec::new(),
            patch: Vec::new(),
            spots: Vec::new(),
            kept: kept::Kept::default(),
            old_kept: kept::Kept::default(),
        }
    }

    /// Registers a dynamically added loose body with the pair-contact state.
    pub(crate) fn add_body(&mut self, existing: &[Body], new_body: &Body) {
        self.colliders.push(new_body.pieces.iter().map(|p| collider(&p.shape)).collect());
        self.kkt_impulses.push((DVec3::ZERO, DVec3::ZERO));
        self.inv_m.push((0, 0.0, InvInertia::Zero));
        self.rot_cache.push(DMat3::IDENTITY);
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
        core::mem::swap(&mut self.kept, &mut self.old_kept);
        self.kept.clear();
        let h = s.step;
        let margin = s.margin;
        let mut has_unmerged_loose = false;
        for (bi, b) in bodies.iter().enumerate() {
            if !b.fixed && b.merged_into.is_none() && group_of.get(bi).copied().flatten().is_none() {
                has_unmerged_loose = true;
                break;
            }
        }
        if self.active {
            // Fast path: if every loose body is merged, only check whether two distinct articulated bodies can collide.
            kn_math::profile::phase("pairs.broad", || {
                self.fill_broad_pairs(bodies, group_of, has_unmerged_loose, margin)
            });
            if !self.pairs_buf.is_empty() {
                kn_math::profile::phase("pairs.narrow", || {
                    let mut manifolds = core::mem::take(&mut self.manifolds);
                    let mut cursors = (0_usize, 0_usize);
                    for idx in 0..self.pairs_buf.len() {
                        let Some(&(a, b)) = self.pairs_buf.get(idx) else { continue };
                        self.collide_pair(a, b, bodies, margin, &mut manifolds, &mut cursors);
                    }
                    self.manifolds = manifolds;
                });
            }
        }
        if has_unmerged_loose && !surfaces.is_empty() {
            let max_top = surfaces.iter().map(|s| s.top).fold(f64::NEG_INFINITY, f64::max);
            for (bi, b) in bodies.iter().enumerate() {
                if b.fixed || b.asleep || b.merged_into.is_some() || group_of.get(bi).copied().flatten().is_some() {
                    continue;
                }
                let max_closing = ((-b.v.y + b.w.length() * b.bound_radius) * h).max(0.0);
                if b.x.y - b.bound_radius > max_top + margin + max_closing {
                    continue;
                }
                collect_loose_ground(bi, b, surfaces, margin, h, &self.old_contacts, &mut self.contacts);
            }
        }
    }

    fn fill_broad_pairs(&mut self, bodies: &[Body], group_of: &[Option<usize>], has_unmerged_loose: bool, margin: f64) {
        self.boxes.clear();
        self.grp_boxes.clear();
        self.pairs_buf.clear();
        if self.rot_cache.len() < bodies.len() {
            self.rot_cache.resize(bodies.len(), DMat3::IDENTITY);
        }
        let grow = 0.5 * (margin + kept::KEEP_SLACK) + 1e-9;
        for (i, b) in bodies.iter().enumerate() {
            if b.fixed || b.pieces.is_empty() {
                continue;
            }
            if !has_unmerged_loose && b.merged_into.is_some() {
                continue;
            }
            // A pair's shapes are collided out to `reach = margin + KEEP_SLACK`: growing each body's AABB by half of
            // `reach` guarantees every pair within `reach` overlaps while rejecting bodies farther apart (such as
            // side-by-side crates 3 cm apart when `reach` is 2.2 cm).
            let r = DMat3::from_quat(b.q);
            if let Some(slot) = self.rot_cache.get_mut(i) {
                *slot = r;
            }
            if let Some((lo, hi)) = body_aabb(b, &r, grow) {
                if self.single_group && b.group != 0 {
                    self.grp_boxes.push((i, lo, hi));
                } else {
                    self.boxes.push((i, lo, hi));
                }
            }
        }
        self.boxes.sort_unstable_by(|x, y| x.1.x.total_cmp(&y.1.x).then_with(|| x.0.cmp(&y.0)));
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
            self.grp_boxes.sort_unstable_by(|x, y| x.1.x.total_cmp(&y.1.x).then_with(|| x.0.cmp(&y.0)));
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

    /// Pair `(a, b)`'s contacts: from its manifold kept since an earlier step if the pair has moved little relative to
    /// each other since (`kept.rs`), else from its shapes collided again out to `margin + KEEP_SLACK` and kept.
    fn collide_pair(
        &mut self,
        a: usize,
        b: usize,
        bodies: &[Body],
        margin: f64,
        manifolds: &mut Vec<ContactManifold<(), ()>>,
        (old_cursor, kept_cursor): &mut (usize, usize),
    ) {
        let (Some(ba), Some(bb)) = (bodies.get(a), bodies.get(b)) else { return };
        let reach = margin + kept::KEEP_SLACK;
        // Quick body-vs-body sphere reject before iterating pieces (crucial for large welded crane composites).
        let body_lim = ba.bound_radius + bb.bound_radius + reach;
        if (ba.x - bb.x).length_squared() > body_lim * body_lim {
            return;
        }
        let at = kept::relative(ba, bb);
        if !self.old_kept.carry_sorted(kept_cursor, (a, b), at, bb.bound_radius, &mut self.kept) {
            self.kept.begin(a, b, at);
            self.collide_shapes((a, ba), (b, bb), reach, manifolds);
            self.kept.end();
        }
        // Advance monotonic cursor in sorted `old_contacts` once per pair instead of binary-searching per point.
        let Self { kept, patch, spots, contacts, old_contacts, rot_cache, .. } = self;
        let old_pair = seek_pair(old_contacts, old_cursor, a, b);
        let ra = rot_cache.get(a).copied().unwrap_or_else(|| DMat3::from_quat(ba.q));
        let rb = rot_cache.get(b).copied().unwrap_or_else(|| DMat3::from_quat(bb.q));
        for (p, points) in kept.last() {
            let normal = (ra * p.n).normalize_or_zero();
            if normal.length_squared() < 0.5 {
                continue;
            }
            let (t1, t2) = tangents(normal);
            if points.len() <= 4 {
                for (pt_idx, &(la, lb)) in points.iter().enumerate() {
                    let (point_a, point_b) = (ba.x + ra * la, bb.x + rb * lb);
                    let dist = (point_b - point_a).dot(normal);
                    if dist <= margin {
                        let impulse = warm_match_hint(old_pair, pt_idx, point_b, normal, t1, t2);
                        contacts.push(PairContact {
                            body_a: a,
                            body_b: b,
                            point_a,
                            point_b,
                            normal,
                            t1,
                            t2,
                            dist,
                            friction: p.friction,
                            impulse,
                        });
                    }
                }
            } else {
                patch.clear();
                patch.extend(points.iter().filter_map(|&(la, lb)| {
                    let (point_a, point_b) = (ba.x + ra * la, bb.x + rb * lb);
                    let dist = (point_b - point_a).dot(normal);
                    (dist <= margin).then_some((point_a, point_b, dist))
                }));
                if patch.len() <= 4 {
                    for (pt_idx, &(point_a, point_b, dist)) in patch.iter().enumerate() {
                        let impulse = warm_match_hint(old_pair, pt_idx, point_b, normal, t1, t2);
                        contacts.push(PairContact {
                            body_a: a,
                            body_b: b,
                            point_a,
                            point_b,
                            normal,
                            t1,
                            t2,
                            dist,
                            friction: p.friction,
                            impulse,
                        });
                    }
                } else {
                    spots.clear();
                    spots.extend(patch.iter().map(|&(at, _, d)| (at, d)));
                    for (pt_idx, i) in reduce::keep(spots, normal).into_iter().flatten().enumerate() {
                        let Some(&(point_a, point_b, dist)) = patch.get(i) else { continue };
                        let impulse = warm_match_hint(old_pair, pt_idx, point_b, normal, t1, t2);
                        contacts.push(PairContact {
                            body_a: a,
                            body_b: b,
                            point_a,
                            point_b,
                            normal,
                            t1,
                            t2,
                            dist,
                            friction: p.friction,
                            impulse,
                        });
                    }
                }
            }
        }
    }

    /// Collides the pieces of bodies `a` and `b` out to `reach`, adding each manifold to the pair begun last in
    /// `kept`: its normal in a's axes, each point on each body in that body's axes.
    fn collide_shapes(
        &mut self,
        (a, ba): (usize, &Body),
        (b, bb): (usize, &Body),
        reach: f64,
        manifolds: &mut Vec<ContactManifold<(), ()>>,
    ) {
        let (Some(ca), Some(cb)) = (self.colliders.get(a), self.colliders.get(b)) else { return };
        let disp = DefaultQueryDispatcher;
        for (pi, pa) in ba.pieces.iter().enumerate() {
            let Some(sa) = ca.get(pi) else { continue };
            let pos_a = ba.x + ba.q * pa.at;
            let pa_body_lim = pa.radius + bb.bound_radius + reach;
            if (pos_a - bb.x).length_squared() > pa_body_lim * pa_body_lim {
                continue;
            }
            let inv_rot_a = (ba.q * pa.rot).conjugate();
            for (pj, pb) in bb.pieces.iter().enumerate() {
                let Some(sb) = cb.get(pj) else { continue };
                if pa.group != 0 && pa.group == pb.group {
                    continue;
                }
                let pos_b = bb.x + bb.q * pb.at;
                let pair_lim = pa.radius + pb.radius + reach;
                if (pos_a - pos_b).length_squared() > pair_lim * pair_lim {
                    continue;
                }
                let rel_p = inv_rot_a * (pos_b - pos_a);
                let rel_q = inv_rot_a * (bb.q * pb.rot);
                let mu = det::sqrt(pa.friction * pb.friction);
                if let (Shape::Box { half_extents: ha }, Shape::Box { half_extents: hb }) = (pa.shape, pb.shape) {
                    let rel_r = DMat3::from_quat(rel_q);
                    let mut box_pts = [(DVec3::ZERO, DVec3::ZERO); box_box::MAX_VERTS];
                    match box_box::collide_cuboids(ha, hb, rel_p, &rel_r, reach, &mut box_pts) {
                        box_box::BoxHit::Separated => continue,
                        box_box::BoxHit::Manifold { normal_a, count } => {
                            let pts =
                                box_pts.iter().take(count).map(|&(la, lb)| (pa.at + pa.rot * la, pb.at + pb.rot * lb));
                            self.kept.patch(pa.rot * normal_a, mu, pts);
                            continue;
                        }
                        box_box::BoxHit::Fallback => {}
                    }
                }
                let pos12 = PPose::from_parts(rel_p, rel_q);
                manifolds.clear();
                if disp.contact_manifolds(&pos12, sa.as_ref(), sb.as_ref(), reach, manifolds, &mut None).is_err() {
                    continue;
                }
                for m in manifolds.iter() {
                    // The piece's frame in its body's: the points and the normal into each body's axes.
                    let points = m
                        .points
                        .iter()
                        .filter(|pt| pt.dist <= reach)
                        .map(|pt| (pa.at + pa.rot * pt.local_p1, pb.at + pb.rot * pt.local_p2));
                    self.kept.patch(pa.rot * m.local_n1, mu, points);
                }
            }
        }
    }

    /// Clears previously written entries of `kkt_impulses` without scanning untouched bodies.
    fn clear_kkt_impulses(&mut self) {
        for idx in self.kkt_touched.drain(..) {
            if let Some(slot) = self.kkt_impulses.get_mut(idx) {
                *slot = (DVec3::ZERO, DVec3::ZERO);
            }
        }
    }

    /// Populates `kkt_impulses` from the current warm-started contacts so KKT assembly matches `solve()` exactly.
    pub(crate) fn sync_kkt_warm(&mut self, bodies: &[Body], group_of: &[Option<usize>]) {
        self.clear_kkt_impulses();
        if self.contacts.is_empty() {
            return;
        }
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
                    if *slot == (DVec3::ZERO, DVec3::ZERO) {
                        self.kkt_touched.push(ea);
                    }
                    slot.0 -= imp;
                    slot.1 -= (c.point_a - b.x).cross(imp);
                }
            }
            let eb = carrier_of(bodies, c.body_b);
            if group_of.get(eb).copied().flatten().is_some()
                && let (Some(b), Some(slot)) = (bodies.get(eb), self.kkt_impulses.get_mut(eb))
            {
                if *slot == (DVec3::ZERO, DVec3::ZERO) {
                    self.kkt_touched.push(eb);
                }
                slot.0 += imp;
                slot.1 += (c.point_b - b.x).cross(imp);
            }
        }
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
        self.clear_kkt_impulses();
        if self.contacts.is_empty() {
            return;
        }
        wake_touching(&self.contacts, bodies);
        if self.inv_m.len() < bodies.len() {
            self.inv_m.resize(bodies.len(), (0, 0.0, InvInertia::Zero));
        }
        self.inv_m_gen = self.inv_m_gen.wrapping_add(1);
        if self.inv_m_gen == 0 {
            self.inv_m.fill((0, 0.0, InvInertia::Zero));
            self.inv_m_gen = 1;
        }
        let gen_id = self.inv_m_gen;
        for c in &self.contacts {
            for raw in [c.body_a, c.body_b] {
                if raw == usize::MAX {
                    continue;
                }
                let ei = carrier_of(bodies, raw);
                if let (Some(slot), Some(b)) = (self.inv_m.get_mut(ei), bodies.get(ei))
                    && slot.0 != gen_id
                {
                    if !b.fixed && !b.asleep && b.merged_into.is_none() {
                        let m = b.total_mass();
                        *slot = if m > 0.0 {
                            (gen_id, 1.0 / m, b.world_inv_inertia())
                        } else {
                            (gen_id, 0.0, InvInertia::Zero)
                        };
                    } else {
                        *slot = (gen_id, 0.0, InvInertia::Zero);
                    }
                }
            }
        }
        let inv_h = 1.0 / h.max(1e-9);
        // What a contact's sweep reads that no sweep changes (its carriers, rows, effective masses and bias) is found
        // once a step (`face.rs`), which also applies loose-body warm starts directly to `vel`.
        self.face_sweeps.run(&mut self.contacts, bodies, group_of, &self.inv_m, gen_id, inv_h, vel, PGS_ITERS);
        // Record net pair-contact impulses on articulated KKT bodies for bidirectional coupling.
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
                    if *slot == (DVec3::ZERO, DVec3::ZERO) {
                        self.kkt_touched.push(ea);
                    }
                    slot.0 -= imp;
                    slot.1 -= (c.point_a - b.x).cross(imp);
                }
            }
            let eb = carrier_of(bodies, c.body_b);
            if group_of.get(eb).copied().flatten().is_some()
                && let (Some(b), Some(slot)) = (bodies.get(eb), self.kkt_impulses.get_mut(eb))
            {
                if *slot == (DVec3::ZERO, DVec3::ZERO) {
                    self.kkt_touched.push(eb);
                }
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

fn seek_pair<'a>(old: &'a [PairContact], cursor: &mut usize, a: usize, b: usize) -> &'a [PairContact] {
    while let Some(c) = old.get(*cursor) {
        if (c.body_a, c.body_b) >= (a, b) {
            break;
        }
        *cursor += 1;
    }
    let start = *cursor;
    let mut end = start;
    while let Some(c) = old.get(end) {
        if c.body_a != a || c.body_b != b {
            break;
        }
        end += 1;
    }
    *cursor = end;
    old.get(start..end).unwrap_or(&[])
}

#[inline]
fn warm_match_hint(old_pair: &[PairContact], hint: usize, point_b: DVec3, n: DVec3, t1: DVec3, t2: DVec3) -> [f64; 3] {
    if let Some(prev) = old_pair.get(hint)
        && (prev.point_b - point_b).length_squared() < 4e-6
    {
        if prev.normal == n && prev.t1 == t1 {
            return [prev.impulse[0].max(0.0), prev.impulse[1], prev.impulse[2]];
        }
        let imp = prev.normal * prev.impulse[0] + prev.t1 * prev.impulse[1] + prev.t2 * prev.impulse[2];
        return [imp.dot(n).max(0.0), imp.dot(t1), imp.dot(t2)];
    }
    warm_match(old_pair, point_b, n, t1, t2)
}

fn warm_match(old_pair: &[PairContact], point_b: DVec3, n: DVec3, t1: DVec3, t2: DVec3) -> [f64; 3] {
    let mut best = None;
    let mut best_d2 = WARM_MATCH * WARM_MATCH;
    for c in old_pair {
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

fn warm_lookup(old: &[PairContact], a: usize, b: usize, point_b: DVec3, n: DVec3, t1: DVec3, t2: DVec3) -> [f64; 3] {
    let start = old.partition_point(|c| (c.body_a, c.body_b) < (a, b));
    let mut end = start;
    while let Some(c) = old.get(end) {
        if c.body_a != a || c.body_b != b {
            break;
        }
        end += 1;
    }
    warm_match(old.get(start..end).unwrap_or(&[]), point_b, n, t1, t2)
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
        let (pts, count) = piece_ground_points(p.shape, at, rot);
        for &pt in pts.iter().take(count) {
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

fn piece_ground_points(shape: Shape, at: DVec3, rot: kn_math::DQuat) -> ([DVec3; 8], usize) {
    let mut pts = [DVec3::ZERO; 8];
    match shape {
        Shape::Box { half_extents: e } => {
            for (i, slot) in pts.iter_mut().enumerate() {
                let s = |bit: usize| if i & bit == 0 { -1.0 } else { 1.0 };
                *slot = at + rot * DVec3::new(s(1) * e.x, s(2) * e.y, s(4) * e.z);
            }
            (pts, 8)
        }
        Shape::Sphere { radius } => {
            let [p0, ..] = &mut pts;
            *p0 = at - DVec3::Y * radius.value();
            (pts, 1)
        }
        Shape::Capsule { half_length, radius } => {
            let ax = rot * DVec3::X;
            let [p0, p1, ..] = &mut pts;
            *p0 = at - ax * half_length.value() - DVec3::Y * radius.value();
            *p1 = at + ax * half_length.value() - DVec3::Y * radius.value();
            (pts, 2)
        }
        Shape::Cylinder { half_length, radius } => {
            let ax = rot * DVec3::X;
            let down = -DVec3::Y + ax * ax.y;
            if down.length() > 1e-3 {
                let d = down.normalize() * radius.value();
                let [p0, p1, ..] = &mut pts;
                *p0 = at - ax * half_length.value() + d;
                *p1 = at + ax * half_length.value() + d;
                (pts, 2)
            } else {
                let u = ax.any_orthonormal_vector();
                let v = ax.cross(u);
                let mut n = 0_usize;
                for s in [-1.0, 1.0] {
                    let c = at + ax * (s * half_length.value());
                    for d in [u, v, -u, -v] {
                        if let Some(slot) = pts.get_mut(n) {
                            *slot = c + d * radius.value();
                            n += 1;
                        }
                    }
                }
                (pts, n)
            }
        }
    }
}
