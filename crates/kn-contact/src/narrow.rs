//! The narrow phase: parry's contact manifolds give each candidate pair's points (the broad phase, `broad.rs`,
//! finds the pairs). Everything is ordered by body index, so the result never depends on timing.

use kn_math::DVec3;
use parry3d_f64::math::Pose as PPose;
use parry3d_f64::query::{ContactManifold, DefaultQueryDispatcher, PersistentQueryDispatcher};

use rayon::prelude::*;

use kn_body::BodyEntry;
use kn_geom::Shape;

use crate::{ContactPoint, ContactSet, Found, Now};

/// Candidate pairs per narrow-phase task.
const NARROW_CHUNK: usize = 128;
/// How far apart (m) two still bodies' points are found, speculatively: Box2D v3's speculative distance (four
/// times its 5 mm linear slop). Each body's bounds reach half of it (`broad.rs`). It was twice this, and a grid of
/// crates 4 cm apart then carried some 200,000 points that never pushed, three quarters of its step.
pub(crate) const MARGIN: f64 = 0.02;
/// How much farther than its speculative distance a pair's manifold is found (m), so that it can be kept for the
/// next steps while the pair moves less than this relative to each other (see `Narrow::collide`).
const KEEP_SLACK: f64 = 0.002;
/// How near (m, on body a) a new point must be to one of the last step's for it to keep that point's impulses
/// when its features have changed: Jolt's contact cache keeps a point's impulse within 1 cm, and Bullet's
/// persistent manifold matches points by distance alone (Coumans, Bullet 2.x `btPersistentManifold`).
const KEEP_DISTANCE: f64 = 0.01;

/// A contact feature told apart by the sub-shape it is on, so warm starting never mixes two sub-shapes' points.
fn sub_feature(feature: u32, subshape: u32) -> u32 {
    feature ^ subshape.wrapping_mul(0x9E37_79B9)
}

/// What the narrow phase reads of the world: the step's length, each body at the step's start, and the bodies.
struct Narrow<'a> {
    dt: f64,
    now: &'a [Now],
    bodies: &'a [BodyEntry],
}

/// Contact points for every candidate pair into `contacts`, warm-started from last step's points (in `contacts`)
/// with the same features; `spare` is the set before last, kept for its storage. The pairs are split into chunks
/// collided on the thread pool, each into its own list, joined in pair order: the result does not depend on the
/// number of threads.
pub fn narrow_phase(
    contacts: &mut ContactSet,
    spare: &mut ContactSet,
    pairs: &[(usize, usize)],
    now: &[Now],
    bodies: &[BodyEntry],
    dt: f64,
) {
    let narrow = Narrow { dt, now, bodies };
    // Fast in-place path when the candidate pair list matches the previous step's pairs: only pairs that moved past
    // `KEEP_SLACK` need re-collision; the rest keep their manifolds and simply rotate their normals in place.
    let same_pairs = pairs.len() == contacts.pairs().len()
        && pairs
            .par_iter()
            .zip(contacts.pairs())
            .with_min_len(NARROW_CHUNK * 2)
            .all(|(&(a, b), p)| (a, b) == (p.a, p.b));
    if same_pairs {
        let mut dirty: Vec<usize> = contacts
            .pairs()
            .par_iter()
            .enumerate()
            .with_min_len(NARROW_CHUNK)
            .filter_map(|(i, p)| (!narrow.keeps(p.a, p.b, p.found)).then_some(i))
            .collect();
        if dirty.is_empty() {
            contacts.turn_kept(now);
            return;
        }
        if dirty.len() * 5 <= pairs.len() {
            let fresh = collide_indexed(contacts, &dirty, &narrow);
            contacts.turn_kept(now);
            contacts.patch(&mut dirty, &fresh, spare);
            return;
        }
    }
    let parts: Vec<ContactSet> = pairs
        .par_chunks(NARROW_CHUNK)
        .map(|chunk| {
            let mut part = ContactSet::default();
            let mut manifolds = Vec::new();
            let mut points = Vec::new();
            // The candidates are sorted, as are the last step's pairs: one search, then a walk.
            let mut at = chunk.first().map_or(0, |&(a, b)| contacts.lower_bound(a, b));
            for &(a, b) in chunk {
                let old = contacts.seek(&mut at, a, b);
                if let Some(found) = narrow.collide(a, b, old, &mut manifolds, &mut points) {
                    part.push(a, b, &points, found);
                }
            }
            part
        })
        .collect();
    let mut next = core::mem::take(spare);
    next.join(&parts);
    *spare = core::mem::replace(contacts, next);
}

/// Re-collides only the pair indices in `dirty` (sorted indices into `contacts.pairs()`) into a compact `ContactSet`.
fn collide_indexed(contacts: &ContactSet, dirty: &[usize], narrow: &Narrow<'_>) -> ContactSet {
    let parts: Vec<ContactSet> = dirty
        .par_chunks(NARROW_CHUNK)
        .map(|chunk| {
            let mut part = ContactSet::default();
            let (mut manifolds, mut points) = (Vec::new(), Vec::new());
            for &idx in chunk {
                let Some(p) = contacts.pairs().get(idx) else { continue };
                let old = Some((contacts.points_of(p), p.found));
                if let Some(found) = narrow.collide(p.a, p.b, old, &mut manifolds, &mut points) {
                    part.push(p.a, p.b, &points, found);
                }
            }
            part
        })
        .collect();
    let mut fresh = ContactSet::default();
    fresh.join(&parts);
    fresh
}

impl Narrow<'_> {
    /// Whether pair `(a, b)`, its manifold found as `found`, keeps it (see [`Narrow::collide`]): no point of b has
    /// moved relative to a by more than the manifold's reach less this step's prediction.
    fn keeps(&self, a: usize, b: usize, found: Found) -> bool {
        let (na, nb) = (self.now(a), self.now(b));
        let (Some(pa), Some(pb)) = (na.pose, nb.pose) else { return false };
        let relative = pa.inverse().compose(&pb);
        let speed = (nb.v - na.v).length() + na.w.length() * na.reach + nb.w.length() * nb.reach + na.push + nb.push;
        let prediction = MARGIN + speed * self.dt;
        if !prediction.is_finite() || !relative.position.is_finite() {
            return false;
        }
        let turn = (relative.rotation * found.relative.rotation.conjugate()).xyz().length();
        // `θ ≤ π sin(θ/2)` on [0, π], and `sin(θ/2)` is the turn's quaternion's vector part.
        // A turn is held to the slack alone, not to a reach a push widened: found as its drive spun it up, a hinged
        // rod kept that step's manifold while it turned 0.4 rad, its points still where the plate had stood from it
        // then, and crossed the plate (#105).
        let swung = core::f64::consts::PI * turn * kn_math::det::max(na.reach, nb.reach);
        let moved = (relative.position - found.relative.position).length() + core::f64::consts::PI * turn * nb.reach;
        moved <= found.reach - prediction && swung <= KEEP_SLACK
    }

    /// A body as it was at the step's start.
    fn now(&self, body: usize) -> Now {
        self.now.get(body).copied().unwrap_or_default()
    }

    /// One pair's contact points into `points`, warm-started from the last step's (`old`), and how they were found.
    ///
    /// A pair keeps last step's manifold while it has moved too little to have brought any new point within its
    /// speculative distance (Jolt's body-pair cache; Bullet's persistent manifolds, Coumans): the manifold was taken
    /// out to `reach`, and since then no point of b has moved by more than `δ = |Δt| + θ r_b` relative to a (`Δt`
    /// the change of b's position in a's coordinates, `θ` of its turn, `r_b` b's farthest point from its origin),
    /// so while `δ ≤ reach − prediction` every point now within `prediction` was within `reach` then. The kept
    /// points' anchors stay on their bodies and their normal turns with a, their friction impulses carried onto it
    /// as vectors (`ContactPoint::carried_to`); their separations are found afresh from the poses each substep. A manifold is found `KEEP_SLACK` beyond its speculative distance so a pair at
    /// rest keeps it.
    fn collide(
        &self,
        a: usize,
        b: usize,
        old: Option<(&[ContactPoint], Found)>,
        manifolds: &mut Vec<ContactManifold<(), ()>>,
        points: &mut Vec<ContactPoint>,
    ) -> Option<Found> {
        points.clear();
        let dt = self.dt;
        let (na, nb) = (self.now(a), self.now(b));
        let (pa, pb) = (na.pose?, nb.pose?);
        let (ea, eb) = (self.bodies.get(a)?, self.bodies.get(b)?);
        let relative = pa.inverse().compose(&pb);
        // The fastest any point of b can close on any point of a: their origins' relative speed plus each one's
        // spin times its reach, `|v_b − v_a| + |ω_a| r_a + |ω_b| r_b`, since a point at `r` moves at `v + ω × r`.
        // The sum of the two speeds, as it was, let two crates falling side by side 4 cm apart find points across
        // the gap that their fall never closes: 180,000 points as the lab's pile landed.
        // A force applied for the coming step adds its velocity change, `push` (round 14 review, finding 1).
        let speed = (nb.v - na.v).length() + na.w.length() * na.reach + nb.w.length() * nb.reach + na.push + nb.push;
        let prediction = MARGIN + speed * dt;
        // parry asserts on a non-finite margin; a body gone non-finite simply finds no contacts.
        if !prediction.is_finite() || !relative.position.is_finite() {
            return None;
        }
        if let Some((kept, found)) = old
            && self.keeps(a, b, found)
        {
            points.extend(kept.iter().map(|p| p.turned_to(pa.rotation * p.local_n)));
            return Some(found);
        }
        let reach = prediction + KEEP_SLACK;
        let pos12 = PPose::from_parts(relative.position, relative.rotation);
        manifolds.clear();
        let mut workspace = None;
        let (shape_a, shape_b) = (ea.collider.as_ref(), eb.collider.as_ref());
        DefaultQueryDispatcher.contact_manifolds(&pos12, shape_a, shape_b, reach, manifolds, &mut workspace).ok()?;
        // A fast pair found only within its speculative reach keeps its points only if its bodies' paths bring it
        // within the margin over the search's time (`advance.rs`, #74). Else it has no points, and, found only out to
        // its nearest, it is searched again next time.
        let nearest = manifolds.iter().flat_map(|m| m.points.iter()).fold(f64::INFINITY, |d, p| d.min(p.dist));
        if nearest > MARGIN
            && nearest.is_finite()
            && speed * dt > MARGIN
            && na.push == 0.0
            && nb.push == 0.0
            && !advance::comes_within_margin([(&na, pa, shape_a), (&nb, pb, shape_b)], dt)
        {
            return Some(Found { relative, reach: nearest });
        }
        let friction = (ea.material.friction * eb.material.friction).sqrt();
        let old = old.map(|(points, _)| points);
        let mut taken = 0_u64;
        if ea.skin.is_some() || eb.skin.is_some() {
            for face in skin::faces(manifolds, (ea, eb), relative) {
                let facing = Facing::of((ea, eb), relative, pa, face.normal, friction);
                for p in &face.met {
                    let warm = old.and_then(|o| kept(o, p.features, p.local_a, &mut taken));
                    points.push(facing.point((p.local_a, p.local_b), p.features, warm));
                }
            }
            return Some(Found { relative, reach });
        }
        for m in manifolds.iter() {
            // A composite shape's manifold is given in its sub-shape's frame; bring it into the body's.
            let found_n = m.subshape_pos1().map_or(m.local_n1, |s| s.transform_vector(m.local_n1));
            let local_n = face_normal(m, (&ea.shape, &eb.shape), relative.rotation, found_n);
            // Found again along that normal where parry's search direction was degenerate (#107).
            let again = refound::refound(m, (shape_a, shape_b), &pos12, local_n, found_n, reach);
            let m = again.as_ref().unwrap_or(m);
            let (sub_a, sub_b) = (m.subshape_pos1().copied(), m.subshape_pos2().copied());
            // The points and the normal are in the bodies' axes already (a cylinder's collider is its parry cylinder
            // turned to lie along x, a compound of one part).
            let facing = Facing::of((ea, eb), relative, pa, local_n, friction);
            // parry's polygonal-feature manifold in 3-D adds its distance search's closest point, features unknown,
            // to the points it clips from the two features: on a face or a line contact the search lands anywhere on
            // the patch, so the extra point duplicated one rim edge of a wheel rolling on its tread and the edge carried
            // a few per cent more support than the other, leaning the wheel 0.0035 rad in a second (#82; the round 14
            // review, finding 4). Inside the clipped points' hull it adds nothing to the support but a lopsided share,
            // so it is kept only where it stands outside that hull (`pruned`; the round 15 review, risk 7).
            let mut cand_stack = [0_usize; 32];
            let mut cand_vec = Vec::new();
            let candidates: &[usize] = if let Some(dst) = cand_stack.get_mut(..m.points.len()) {
                for (i, slot) in dst.iter_mut().enumerate() {
                    *slot = i;
                }
                dst
            } else {
                cand_vec.extend(0..m.points.len());
                cand_vec.as_slice()
            };
            let at = |i: usize| {
                m.points.get(i).map(|p| {
                    let local = sub_a.map_or(p.local_p1, |s| s.transform_point(p.local_p1));
                    (local, p.dist, known(p.fid1.0, p.fid2.0))
                })
            };
            for p in pruned(candidates, at, local_n).into_iter().filter_map(|i| m.points.get(i)) {
                let features = (sub_feature(p.fid1.0, m.subshape1), sub_feature(p.fid2.0, m.subshape2));
                let local_a = sub_a.map_or(p.local_p1, |s| s.transform_point(p.local_p1));
                let local_b = sub_b.map_or(p.local_p2, |s| s.transform_point(p.local_p2));
                let warm = old.and_then(|o| kept(o, features, local_a, &mut taken));
                points.push(facing.point((local_a, local_b), features, warm));
            }
        }
        Some(Found { relative, reach })
    }
}

/// What every point of one manifold shares: its normal, friction and each side's roundness there.
struct Facing<'a> {
    shapes: (&'a Shape, &'a Shape),
    normal: DVec3,
    /// The normal in a's axes, and in b's.
    local_n: DVec3,
    n_b: DVec3,
    friction: f64,
    /// Each side's radius of curvature along its own outward normal; a dented box is flat, as a box is.
    round: [f64; 2],
}

impl<'a> Facing<'a> {
    /// Along `local_n` (a's axes) between `a`, turned as `pa`, and `b`, `relative` to it.
    fn of(
        (a, b): (&'a BodyEntry, &'a BodyEntry),
        relative: kn_body::Pose,
        pa: kn_body::Pose,
        local_n: DVec3,
        friction: f64,
    ) -> Self {
        let n_b = relative.rotation.conjugate() * local_n;
        let round = [curvature(&a.shape, local_n), curvature(&b.shape, -n_b)];
        Self { shapes: (&a.shape, &b.shape), normal: pa.rotation * local_n, local_n, n_b, friction, round }
    }

    /// The point at `local_a` and `local_b`, carrying on from `warm`.
    fn point(&self, at: (DVec3, DVec3), features: (u32, u32), warm: Option<&ContactPoint>) -> ContactPoint {
        let warm = warm.map(|c| c.turned_to(self.normal));
        let ((local_a, local_b), [round_a, round_b]) = (at, self.round);
        ContactPoint {
            local_a,
            local_b,
            normal: self.normal,
            local_n: self.local_n,
            friction: self.friction,
            features,
            lambda_n: warm.map_or(0.0, |c| c.lambda_n),
            lambda_t: warm.map_or([0.0; 2], |c| c.lambda_t),
            round: self.round,
            centre_a: centre(self.shapes.0, local_a, -self.local_n, round_a),
            centre_b: centre(self.shapes.1, local_b, self.n_b, round_b),
            // A point that continues one keeps its anchor: material points on each body, wherever the
            // contact is found now.
            stick: warm.map_or([local_a, local_b], |c| c.stick),
            anchored: warm.is_some_and(|c| c.anchored),
        }
    }
}

/// Where an unknown-feature point must stand outside the clipped points' hull to add to the support, m: rounding
/// (a witness on the hull's edge lies on it to 1e-15 of the part's size).
const ON_HULL: f64 = 1e-9;
/// The most points a pair keeps: two packed constraints of four.
const MOST_POINTS: usize = 8;

/// The points of a manifold kept: the vertices of the hull of its support, at most [`MOST_POINTS`].
///
/// A face resting on another is held by normal forces anywhere in the hull of its contact points (the support
/// polygon), and a load whose line of action passes inside it is balanced without tipping. Points inside the hull add
/// only shares of the same support. Kept to four (Jolt's and Bullet's rule), a pentagon of support lost a corner: a
/// square face clipped by a rotated edge rests on (−1, −1), (1, 1), (−1, 1), (1, 0), (0, −1), and a load through
/// (0.45, −0.45), inside it, is outside every four of them (the round 15 review, risk 7). So every vertex of the hull is
/// kept, the points inside and on its edges dropped (parry's box-on-box manifold clips both faces and adds the edges'
/// crossings: ten points for a box landing a milliradian askew, whose hull is the face's eight-cornered clip). Past
/// eight vertices (a cylinder's end face, a polygon of its circle) the vertex whose triangle with its neighbours is
/// smallest is dropped, one at a time: the support lost is that triangle's area (a 16-gon's octagon keeps 90 % of it).
///
/// An unknown-feature point (parry's distance witness) is kept only where it stands outside the known points' hull by
/// more than [`ON_HULL`]; with no known point, the unknown ones are the manifold. At most four points, all kept, keep
/// their order. Ties keep the first, so the choice is the same on any thread. `at` gives a candidate's point on body a,
/// its separation and whether its features are known; `n` is the normal in a's axes. Returns the kept candidates in
/// their order.
fn pruned(candidates: &[usize], at: impl Fn(usize) -> Option<(DVec3, f64, bool)>, n: DVec3) -> Vec<usize> {
    let (u, v) = n.normalize_or(DVec3::Z).any_orthonormal_pair();
    let plane = |i: usize| at(i).map_or((0.0, 0.0), |p| (p.0.dot(u), p.0.dot(v)));
    let known: Vec<usize> = candidates.iter().copied().filter(|&i| at(i).is_some_and(|p| p.2)).collect();
    let points: Vec<usize> = if known.is_empty() {
        candidates.to_vec()
    } else {
        let hull = hull_of(&known, &plane);
        let outside = |i: usize| distance_outside(&hull, &plane, plane(i)) > ON_HULL;
        candidates.iter().copied().filter(|&i| known.binary_search(&i).is_ok() || outside(i)).collect()
    };
    if points.len() <= 4 {
        return points;
    }
    let mut hull = hull_of(&points, &plane);
    while hull.len() > MOST_POINTS {
        let k = hull.len();
        let area = |j: usize| {
            let (a, b, c) = (hull.get((j + k - 1) % k), hull.get(j), hull.get((j + 1) % k));
            match (a, b, c) {
                (Some(&a), Some(&b), Some(&c)) => cross(plane(a), plane(b), plane(c)).abs(),
                _ => f64::INFINITY,
            }
        };
        let mut least = 0;
        for j in 1..k {
            if area(j) < area(least) {
                least = j;
            }
        }
        hull.remove(least);
    }
    hull.sort_unstable();
    hull
}

/// `(b − a) × (c − a)` in the plane.
fn cross(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

/// The vertices of the convex hull of `points` in the plane (`plane` gives each one's coordinates), counter-clockwise,
/// points on its edges and repeats dropped (Andrew's monotone chain; de Berg et al., *Computational Geometry*, 3rd ed.,
/// section 1.1). Ties keep the first, so the hull is the same on any thread.
fn hull_of(points: &[usize], plane: &impl Fn(usize) -> (f64, f64)) -> Vec<usize> {
    let mut sorted = points.to_vec();
    sorted.sort_by(|&a, &b| {
        let (pa, pb) = (plane(a), plane(b));
        pa.0.total_cmp(&pb.0).then(pa.1.total_cmp(&pb.1))
    });
    sorted.dedup_by(|a, b| plane(*a) == plane(*b));
    if sorted.len() <= 2 {
        return sorted;
    }
    let mut hull: Vec<usize> = Vec::with_capacity(2 * sorted.len());
    for pass in [true, false] {
        let start = hull.len();
        let order: Vec<usize> = if pass { sorted.clone() } else { sorted.iter().rev().copied().collect() };
        for i in order {
            while hull.len() >= start + 2 {
                let (Some(&a), Some(&b)) = (hull.get(hull.len() - 2), hull.last()) else { break };
                if cross(plane(a), plane(b), plane(i)) > 0.0 {
                    break;
                }
                hull.pop();
            }
            hull.push(i);
        }
        // The last point of each chain is the first of the next.
        hull.pop();
    }
    hull
}

/// How far a point `p` stands outside the convex hull `hull` (counter-clockwise, as [`hull_of`] gives it), m; zero
/// or less inside. A hull of one or two points is that point or segment.
fn distance_outside(hull: &[usize], plane: &impl Fn(usize) -> (f64, f64), p: (f64, f64)) -> f64 {
    let along = |a: (f64, f64), b: (f64, f64)| {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let len2 = dx * dx + dy * dy;
        let t = if len2 > 0.0 { (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
        let (ex, ey) = (p.0 - a.0 - t * dx, p.1 - a.1 - t * dy);
        kn_math::det::sqrt(ex * ex + ey * ey)
    };
    match hull {
        [] => f64::INFINITY,
        [a] => along(plane(*a), plane(*a)),
        [a, b] => along(plane(*a), plane(*b)),
        _ => {
            let k = hull.len();
            let mut most = f64::NEG_INFINITY;
            for j in 0..k {
                let (Some(&a), Some(&b)) = (hull.get(j), hull.get((j + 1) % k)) else { continue };
                let (pa, pb) = (plane(a), plane(b));
                let len = kn_math::det::sqrt((pb.0 - pa.0).powi(2) + (pb.1 - pa.1).powi(2));
                if len > 0.0 {
                    most = kn_math::det::max(most, -cross(pa, pb, p) / len);
                }
            }
            most
        }
    }
}

/// Whether a manifold point's features are known (parry's packed id 0 is unknown).
fn known(a: u32, b: u32) -> bool {
    a != 0 || b != 0
}

/// A manifold's normal (from a to b, in a's axes) exactly: where its points lie on a flat face of either shape (a box's
/// face, a cylinder's end), that face's own normal, else parry's (`found`). parry's polygonal-feature contact takes
/// its normal from its distance search, whose tolerance left a wheel's rim on the ground with a normal 1.3e-6 rad off
/// the ground's face, a different tilt each search and each heading, so a braked wheel stopped 1e-9 rad/s apart turned
/// and unturned (the round 14 review, risk 6). A face's points have the face's normal by definition; of two faces, the
/// one nearer `found`.
///
/// Where a box's points all lie on one of its faces, that face's normal is taken whatever parry's search found
/// ([`box_face`]): a wheel lying on the ground exactly at zero distance touches along a line, where the
/// search's direction is degenerate (at scene I's wagon 70 it was (−0.995, 0.098, 0), on flat ground, and no point
/// carried a face's feature id), and the train's first step took 44.7 kJ from it (spike `train`).
fn face_normal(m: &ContactManifold<(), ()>, (a, b): (&Shape, &Shape), turn: kn_math::DQuat, found: DVec3) -> DVec3 {
    let face_a = box_face(a, m.points.iter().map(|p| p.local_p1))
        .or_else(|| m.points.iter().any(|p| p.fid1.is_face()).then(|| flat(a, found)).flatten());
    let face_b = box_face(b, m.points.iter().map(|p| p.local_p2))
        .or_else(|| m.points.iter().any(|p| p.fid2.is_face()).then(|| flat(b, -(turn.conjugate() * found))).flatten());
    let face_b = face_b.map(|n| -(turn * n));
    match (face_a, face_b) {
        (Some(x), Some(y)) => {
            if found.dot(y) > found.dot(x) {
                y
            } else {
                x
            }
        }
        (Some(x), None) | (None, Some(x)) => x,
        (None, None) => found,
    }
}

/// The outward normal of the one face of a box (`shape`) that every point (its own axes) lies on, if there is one: a
/// box's surface point lies on a face where its coordinate along that axis is the half extent, to the rounding of the
/// box's size, so a point inside a face lies on one, on an edge two, at a corner three. The face is the one their
/// sets share, where exactly one is: a wheel's line across a kerb's edge, its end on the top and the side, is on the
/// top; two planks crossed, every corner of their square on an edge of each, are on the lower's top (the round 18
/// review, finding 3: taken only where every point lay inside one face, an edge point sent the normal back to parry's
/// search direction, degenerate at zero distance, #59). A lone point on an edge or a corner decides nothing.
fn box_face(shape: &Shape, points: impl Iterator<Item = DVec3>) -> Option<DVec3> {
    let Shape::Box { half_extents: h } = *shape else { return None };
    let tol = 1e-9 * h.max_element();
    // The faces every point so far lies on, as a set of six (+x, −x, +y, −y, +z, −z).
    let mut common = [true; 6];
    let mut any = false;
    for p in points {
        any = true;
        let mut on = [false; 6];
        for (k, (c, half)) in [(p.x, h.x), (p.y, h.y), (p.z, h.z)].into_iter().enumerate() {
            if (c.abs() - half).abs() <= tol
                && let Some(slot) = on.get_mut(2 * k + usize::from(c < 0.0))
            {
                *slot = true;
            }
        }
        for (all, here) in common.iter_mut().zip(on) {
            *all &= here;
        }
    }
    let axes = [DVec3::X, -DVec3::X, DVec3::Y, -DVec3::Y, DVec3::Z, -DVec3::Z];
    let mut shared = common.iter().zip(axes).filter(|(on, _)| **on).map(|(_, n)| n);
    match (any, shared.next(), shared.next()) {
        (true, Some(n), None) => Some(n),
        _ => None,
    }
}

/// The outward normal of `shape`'s flat face nearest the outward direction `n` (its own axes), if it has one there: a
/// box's face along its nearest axis, a cylinder's end along its axis (x) when `n` is within about 8° of it (past that a
/// cylinder's point is on its side or its rim).
fn flat(shape: &Shape, n: DVec3) -> Option<DVec3> {
    let sign = |v: f64| if v < 0.0 { -1.0 } else { 1.0 };
    match *shape {
        Shape::Box { .. } => {
            let a = n.abs();
            Some(if a.x >= a.y && a.x >= a.z {
                DVec3::X * sign(n.x)
            } else if a.y >= a.z {
                DVec3::Y * sign(n.y)
            } else {
                DVec3::Z * sign(n.z)
            })
        }
        Shape::Cylinder { .. } if n.x.abs() > 0.99 => Some(DVec3::X * sign(n.x)),
        _ => None,
    }
}

/// A cylinder's contact is round while its outward normal's part square to its axis (`√(1 − n_x²)`, the cosine of
/// the camber) is above this: up to 60° of camber. Past it the cylinder lies nearly on its end, on its rim's edge or
/// its face, and the contact is taken as flat.
const ROUND_PART: f64 = 0.5;

/// The distance along the contact normal `n` (the shape's own axes, outward) from `shape`'s centre of curvature there
/// to the point: a sphere's or capsule's radius anywhere (a capsule is a swept sphere); for a cylinder on its side or
/// its rim, where the normal through the point meets the axis: `R / √(1 − n_x²)`, `R` on its side and more on its rim
/// as camber tilts the normal along the axis (the apex of the cone the rim's normals sweep). That centre is on the axis,
/// so a spin about it never moves it, and the point is exactly the centre plus this along the normal, as each solver
/// builds it. Zero on a flat face, an edge or a corner. A wheel cambered past a milliradian was once read as touching
/// on an edge, flat, its friction anchored to the rim's material point, which turns away from the contact as it
/// rolls: on a 2 % crowned road a rolling axle went 10 cm beyond its speed's integral in 1 s and split its steps (the
/// round 12 review, finding 1).
fn curvature(shape: &Shape, n: DVec3) -> f64 {
    let square = kn_math::det::sqrt(kn_math::det::max(1.0 - n.x * n.x, 0.0));
    match *shape {
        Shape::Sphere { radius } | Shape::Capsule { radius, .. } => radius.value(),
        Shape::Cylinder { radius, .. } if square > ROUND_PART => radius.value() / square,
        Shape::Box { .. } | Shape::Cylinder { .. } => 0.0,
    }
}

/// A contact point's centre of curvature on `shape` (its own axes), the point being `local` and `inward` the normal
/// into the shape there: a sphere's centre, the point of a capsule's segment level with the point, or the point of a
/// cylinder's axis its normal meets ([`curvature`]), exactly, so a round side's contact is built from its centre (spike W, `wheelspin-RESULTS.md`). Taken as
/// the point less its radius along the normal, it carried the narrow phase's own error (parry's EPA, some 6 µm on a
/// 50 mm rotor): off its axis, it orbited the axis as the body turned. The point itself where the radius is zero.
fn centre(shape: &Shape, local: DVec3, inward: DVec3, round: f64) -> DVec3 {
    if round <= 0.0 {
        return local;
    }
    match *shape {
        Shape::Sphere { .. } => DVec3::ZERO,
        Shape::Capsule { half_length, .. } => {
            DVec3::new(local.x.clamp(-half_length.value(), half_length.value()), 0.0, 0.0)
        }
        // Where the normal through the point meets the axis: level with it on the side, beyond the rim under camber.
        Shape::Cylinder { .. } => DVec3::new(local.x + inward.x * round, 0.0, 0.0),
        Shape::Box { .. } => local + inward * round,
    }
}

/// The last step's point a new one continues, so that it keeps its impulses: the one with the same features, or
/// else the nearest within [`KEEP_DISTANCE`] that no other new point has taken. A face resting on a face is
/// clipped from whichever face parry takes as the reference, and a tilt of microradians can swap it: every point
/// is then the same corner under new features, and starting them all from nothing let the support fall onto the
/// others, which rocked the box and swapped the faces again, so a column of four crates never came to rest.
fn kept<'a>(
    old: &'a [ContactPoint],
    features: (u32, u32),
    local_a: DVec3,
    taken: &mut u64,
) -> Option<&'a ContactPoint> {
    let bit = |i: usize| u32::try_from(i).ok().and_then(|i| 1_u64.checked_shl(i)).unwrap_or(0);
    let free = |i: &usize| *taken & bit(*i) == 0;
    let same = old.iter().enumerate().filter(|(i, _)| free(i)).find(|(_, c)| c.features == features);
    let near = || {
        old.iter()
            .enumerate()
            .filter(|(i, _)| free(i))
            .map(|(i, c)| (i, c, c.local_a.distance_squared(local_a)))
            .filter(|&(_, _, d)| d < KEEP_DISTANCE * KEEP_DISTANCE)
            .min_by(|x, y| x.2.total_cmp(&y.2))
            .map(|(i, c, _)| (i, c))
    };
    let (i, c) = same.or_else(near)?;
    *taken |= bit(i);
    Some(c)
}

mod active;
mod advance;
mod refound;
mod skin;
#[cfg(test)]
mod tests;

pub use active::{narrow_active, refresh_kept, sleepers_keep};
