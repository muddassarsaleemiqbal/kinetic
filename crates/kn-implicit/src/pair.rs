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
mod ground;
mod kept;
mod reduce;
#[cfg(test)]
mod tests;
mod warm;

use ground::collect_loose_ground;
use warm::{seek_pair, warm_match_hint};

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
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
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
#[derive(Clone, serde::Serialize, serde::Deserialize)]
pub(crate) struct PairState {
    /// Whether any dynamic pair can ever collide (false on crane-only scenes -> zero overhead).
    pub active: bool,
    /// When every non-zero-group moving body shares one group, two non-zero bodies can never collide.
    single_group: bool,
    /// Pre-built parry colliders per `[body][piece]`. A save leaves them out; a restored solver makes them again from
    /// its bodies' pieces ([`PairState::rebuild_colliders`]), as [`PairState::new`] made them.
    #[serde(skip)]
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
    /// Reusable broad-phase AABB scratch buffers (`boxes` for group-0 or all, `grp_boxes` when `single_group`), filled anew each step
    /// (left out of a save).
    #[serde(skip)]
    boxes: Vec<Boxed>,
    #[serde(skip)]
    grp_boxes: Vec<Boxed>,
    /// Per-step cached world rotation matrices `DMat3::from_quat(b.q)`, shared by broad and narrow phase.
    rot_cache: Vec<DMat3>,
    /// Reusable candidate pair scratch buffer.
    pairs_buf: Vec<(usize, usize)>,
    /// Generation-stamped inverse-mass scratch buffer `(gen, inv_mass, inv_inertia)` so untouched slots need no zeroing.
    inv_m: Vec<(u32, f64, InvInertia)>,
    inv_m_gen: u32,
    /// Reusable compact face-based PGS scratch buffers.
    face_sweeps: face::FaceSweeps,
    /// Reusable narrow-phase manifold scratch buffer, cleared before each use (left out of a save).
    #[serde(skip)]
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

/// A body and the corners of the box round it, the least and the greatest.
type Boxed = (usize, DVec3, DVec3);

/// The axis that `boxes` are spread the widest along: rows of machines stand along one, and swept along another every box meets every other.
fn widest(boxes: &[Boxed]) -> usize {
    let none = (DVec3::INFINITY, DVec3::NEG_INFINITY);
    let (lo, hi) = boxes.iter().fold(none, |(lo, hi), b| (lo.min(b.1), hi.max(b.1)));
    let spread = hi - lo;
    let wider = |a: usize, b: usize| if spread[b] > spread[a] { b } else { a };
    wider(wider(0, 1), 2)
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

/// Each body's pieces' colliders.
fn colliders_of(bodies: &[Body]) -> Vec<Vec<SharedShape>> {
    bodies.iter().map(|b| b.pieces.iter().map(|p| collider(&p.shape)).collect()).collect()
}

impl PairState {
    /// Makes the colliders again from the bodies' pieces, after a restore.
    pub(crate) fn rebuild_colliders(&mut self, bodies: &[Body]) {
        self.colliders = colliders_of(bodies);
    }

    /// Makes body `i`'s collider again after its shape changed, and forgets the manifolds found with the one it had.
    pub(crate) fn rebuild_collider(&mut self, i: usize, bodies: &[Body]) {
        self.kept.forget(i);
        if let (Some(c), Some(b)) = (self.colliders.get_mut(i), bodies.get(i)) {
            *c = b.pieces.iter().map(|p| collider(&p.shape)).collect();
        }
    }

    /// Builds collider cache and detects whether any moving pair can collide.
    pub(crate) fn new(bodies: &[Body], jointed_pairs: &[(usize, usize)]) -> Self {
        let mut jointed: Vec<(usize, usize)> =
            jointed_pairs.iter().map(|&(a, b)| if a <= b { (a, b) } else { (b, a) }).collect();
        jointed.sort_unstable();
        jointed.dedup();
        let colliders = colliders_of(bodies);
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
        // With one linked group, its bodies are paired with the bodies outside it alone: boxed only where they may meet
        // the box round all of those, which nearly none of a crane's bodies does.
        let mut round: Option<(DVec3, DVec3)> = None;
        for in_group in [false, true] {
            if in_group && (!self.single_group || round.is_none()) {
                break;
            }
            for (i, b) in bodies.iter().enumerate() {
                if b.fixed || b.pieces.is_empty() || (self.single_group && b.group != 0) != in_group {
                    continue;
                }
                if !has_unmerged_loose && b.merged_into.is_some() {
                    continue;
                }
                if in_group
                    && round.is_some_and(|(lo, hi)| {
                        let far = DVec3::splat(b.local_center.length() + b.local_half.length() + grow);
                        (b.x - far).cmpgt(hi).any() || (b.x + far).cmplt(lo).any()
                    })
                {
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
                    if in_group {
                        self.grp_boxes.push((i, lo, hi));
                    } else {
                        self.boxes.push((i, lo, hi));
                        round = Some(round.map_or((lo, hi), |(l, h)| (l.min(lo), h.max(hi))));
                    }
                }
            }
        }
        self.sweep_boxes(bodies, group_of);
        self.pairs_buf.sort_unstable();
    }

    /// The pairs of boxes that overlap and may collide, along the axis the boxes are spread the widest on (`docs/decisions.md` §1549).
    fn sweep_boxes(&mut self, bodies: &[Body], group_of: &[Option<usize>]) {
        let k = widest(&self.boxes);
        let apart = |(lo_a, hi_a): (DVec3, DVec3), (lo_b, hi_b): (DVec3, DVec3)| {
            lo_b.cmpgt(hi_a).any() || hi_b.cmplt(lo_a).any()
        };
        let in_order = |x: &Boxed, y: &Boxed| x.1[k].total_cmp(&y.1[k]).then_with(|| x.0.cmp(&y.0));
        self.boxes.sort_unstable_by(in_order);
        for idx in 0..self.boxes.len() {
            let Some(&(ia, lo_a, hi_a)) = self.boxes.get(idx) else { continue };
            for &(ib, lo_b, hi_b) in self.boxes.iter().skip(idx + 1) {
                if lo_b[k] > hi_a[k] {
                    break;
                }
                if apart((lo_a, hi_a), (lo_b, hi_b)) {
                    continue;
                }
                let (a, b) = if ia < ib { (ia, ib) } else { (ib, ia) };
                if self.pair_eligible(a, b, bodies, group_of) {
                    self.pairs_buf.push((a, b));
                }
            }
        }
        if self.single_group && !self.boxes.is_empty() && !self.grp_boxes.is_empty() {
            self.grp_boxes.sort_unstable_by(in_order);
            let mut g_start = 0_usize;
            for &(ia, lo_a, hi_a) in &self.boxes {
                while g_start < self.grp_boxes.len() && self.grp_boxes.get(g_start).is_some_and(|g| g.2[k] < lo_a[k]) {
                    g_start += 1;
                }
                for &(ib, lo_b, hi_b) in self.grp_boxes.iter().skip(g_start) {
                    if lo_b[k] > hi_a[k] {
                        break;
                    }
                    if apart((lo_a, hi_a), (lo_b, hi_b)) {
                        continue;
                    }
                    let (a, b) = if ia < ib { (ia, ib) } else { (ib, ia) };
                    if self.pair_eligible(a, b, bodies, group_of) {
                        self.pairs_buf.push((a, b));
                    }
                }
            }
        }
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
        self.press_linked(bodies, group_of);
    }

    /// Adds every contact's impulse to the articulated bodies it presses (a merged crate's to its carrier).
    fn press_linked(&mut self, bodies: &[Body], group_of: &[Option<usize>]) {
        let Self { contacts, kkt_impulses, kkt_touched, .. } = self;
        let linked = |raw: usize| {
            let i = if raw == usize::MAX { raw } else { carrier_of(bodies, raw) };
            group_of.get(i).copied().flatten().and_then(|_| bodies.get(i)).map(|b| (i, b.x))
        };
        for pair in pairs_of(contacts) {
            let sides = pair.first().map_or([None; 2], |c| [linked(c.body_a), linked(c.body_b)]);
            if sides == [None; 2] {
                continue;
            }
            for c in pair {
                let imp = c.normal * c.impulse[0] + c.t1 * c.impulse[1] + c.t2 * c.impulse[2];
                if imp == DVec3::ZERO {
                    continue;
                }
                for (side, point, imp) in [(sides[0], c.point_a, -imp), (sides[1], c.point_b, imp)] {
                    let Some((i, x)) = side else { continue };
                    let Some(slot) = kkt_impulses.get_mut(i) else { continue };
                    if *slot == (DVec3::ZERO, DVec3::ZERO) {
                        kkt_touched.push(i);
                    }
                    slot.0 += imp;
                    slot.1 += (point - x).cross(imp);
                }
            }
        }
    }

    /// Solves all loose-body and dynamic pair contacts by warm-started PGS, updating `vel` in place, leaving in `moving`
    /// the velocities the bodies move by (the biased pass's, `face.rs`; empty if no contact was solved) and recording
    /// net pair impulses on articulated KKT bodies for bidirectional coupling.
    pub(crate) fn solve(
        &mut self,
        bodies: &mut [Body],
        group_of: &[Option<usize>],
        vel: &mut [(DVec3, DVec3)],
        moving: &mut Vec<(DVec3, DVec3)>,
        h: f64,
    ) {
        self.clear_kkt_impulses();
        moving.clear();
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
        for c in pairs_of(&self.contacts).filter_map(<[PairContact]>::first) {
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
        self.face_sweeps.run(&mut self.contacts, bodies, group_of, &self.inv_m, gen_id, inv_h, vel, moving, PGS_ITERS);
        // Record net pair-contact impulses on articulated KKT bodies for bidirectional coupling.
        self.press_linked(bodies, group_of);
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

/// The contacts pair by pair: they stand sorted by their bodies.
fn pairs_of(contacts: &[PairContact]) -> impl Iterator<Item = &[PairContact]> {
    contacts.chunk_by(|p, q| (p.body_a, p.body_b) == (q.body_a, q.body_b))
}

fn wake_touching(contacts: &[PairContact], bodies: &mut [Body]) {
    for c in pairs_of(contacts).filter_map(<[PairContact]>::first) {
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
