//! The packed solver's contact constraints, two to a bundle: up to four points between two bodies sharing one
//! normal, one constraint a lane ([`LANES`]), stored lane by lane (structure of arrays) so the passes work both at
//! once (Box2D v3's wide contact constraints; Catto, "Solver2D", 2024). The constraints of a bundle are of one
//! colour, so no two share a body.
//!
//! A bundle keeps only what the passes cannot form cheaply: each point's anchors, separation, effective masses,
//! drifts and impulses, and each constraint's normal, friction directions and its bodies' inverse masses and
//! inertias. The rows' angular terms `r × d` and responses `I⁻¹ (r × d)` are formed in each pass from those, in
//! registers: storing them made a constraint 1.7 KB, and with ten threads the passes waited on memory (a 10,000-box
//! pile's constraints were 17 MB, read and written sixteen times a step). The effective masses and the inertias are
//! fixed for the step, as Box2D v3 fixes a contact's masses for the step; each substep moves the anchors to the
//! bodies' new start poses.

use kn_math::DVec3;

use super::STILL;
use super::state::BodyMass;
use super::wide::{LANES, Mask, WSym, WVec, Wide};
use crate::pose::Pose;
use crate::world::ContactPoint;

/// The most points in one constraint; a pair with more gets several (Rapier does the same).
pub(crate) const MAX_POINTS: usize = 4;
/// Below this `Σ m⁻¹ + (r × d) · I⁻¹ (r × d)` a row has nothing to move and no effective mass.
const NO_RESPONSE: f64 = 1e-12;

/// One contact point in each lane.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Point {
    /// The anchors relative to each body's centre of mass at the substep's start, in world axes.
    pub(crate) ra: WVec,
    pub(crate) rb: WVec,
    /// The separation at the substep's start.
    pub(crate) s0: Wide,
    /// The normal row's, then the two friction rows': effective mass `1 / (Σ m⁻¹ + (r × d) · I⁻¹ (r × d))` (0 if
    /// nothing moves), ...
    pub(crate) mass: [Wide; 3],
    /// ... how far the bodies' free motion over the substep moves the point along the row beyond what their end
    /// velocities give, `J ε` ([`BodyMass::drift`]), ...
    pub(crate) drift: [Wide; 3],
    /// ... and accumulated impulse.
    pub(crate) lambda: [Wide; 3],
}

/// A row's angular terms on each side, `r × d`, and their responses, `I⁻¹ (r × d)`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Terms {
    pub(crate) ca: WVec,
    pub(crate) cb: WVec,
    pub(crate) ia: WVec,
    pub(crate) ib: WVec,
}

/// What a lane needs to be filled in: its bodies, its still side's pose, and its points.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Head {
    pub(crate) a: u32,
    pub(crate) b: u32,
    pub(crate) still: Pose,
    pub(crate) first: usize,
    pub(crate) count: usize,
    pub(crate) friction: f64,
    pub(crate) n: DVec3,
}

/// What only the step's start reads of a bundle's lanes: where their points are in the contact set, and their
/// still sides' poses.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Lanes {
    pub(crate) first: [usize; LANES],
    pub(crate) still: [Pose; LANES],
}

/// Contact constraints, one a lane. An unused lane has no bodies and no points.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Bundle {
    /// Each side's packed body, or [`STILL`].
    pub(crate) a: [u32; LANES],
    pub(crate) b: [u32; LANES],
    /// How many points each lane has.
    pub(crate) count: [u32; LANES],
    pub(crate) friction: Wide,
    /// Each side's inverse mass and inverse inertia in world axes (zero for a still side), for the step.
    pub(crate) inv_mass: [Wide; 2],
    pub(crate) inv_inertia: [WSym; 2],
    /// The step's world normal, from a to b, and its friction directions.
    pub(crate) n: WVec,
    pub(crate) t: [WVec; 2],
    pub(crate) points: [Point; MAX_POINTS],
}

impl Bundle {
    /// A bundle with every lane unused.
    pub(crate) const EMPTY: Self = Self {
        a: [STILL; LANES],
        b: [STILL; LANES],
        count: [0; LANES],
        friction: Wide::ZERO,
        inv_mass: [Wide::ZERO; 2],
        inv_inertia: [WSym::ZERO; 2],
        n: WVec::ZERO,
        t: [WVec::ZERO; 2],
        points: [Point {
            ra: WVec::ZERO,
            rb: WVec::ZERO,
            s0: Wide::ZERO,
            mass: [Wide::ZERO; 3],
            drift: [Wide::ZERO; 3],
            lambda: [Wide::ZERO; 3],
        }; MAX_POINTS],
    };

    /// The most points any lane has.
    pub(crate) fn used(&self) -> usize {
        self.count.iter().map(|&c| usize::try_from(c).unwrap_or(0)).max().unwrap_or(0).min(MAX_POINTS)
    }

    /// The lanes that have a point `k`.
    pub(crate) fn has(&self, k: usize) -> Mask {
        Mask::from_flags(self.count.map(|c| usize::try_from(c).is_ok_and(|c| k < c)))
    }

    /// The normal and the friction directions.
    pub(crate) fn dirs(&self) -> [WVec; 3] {
        [self.n, self.t[0], self.t[1]]
    }

    /// Writes lane `lane`'s head (or empties it); its points are filled in by [`Bundle::prepare`].
    pub(crate) fn set_head(&mut self, lanes: &mut Lanes, lane: usize, head: Option<&Head>) {
        let empty = Head { a: STILL, b: STILL, still: Pose::IDENTITY, first: 0, count: 0, friction: 0.0, n: DVec3::Y };
        let h = head.unwrap_or(&empty);
        let slots = (self.a.get_mut(lane), self.b.get_mut(lane), self.count.get_mut(lane));
        let (Some(a), Some(b), Some(count)) = slots else { return };
        (*a, *b, *count) = (h.a, h.b, u32::try_from(h.count).unwrap_or(0));
        if let (Some(first), Some(still)) = (lanes.first.get_mut(lane), lanes.still.get_mut(lane)) {
            (*first, *still) = (h.first, h.still);
        }
        self.friction.set(lane, h.friction);
        let t = tangents(h.n);
        self.n.set(lane, h.n);
        self.t[0].set(lane, t[0]);
        self.t[1].set(lane, t[1]);
    }

    /// Lane `lane`'s bodies, still pose and points.
    fn lane<'p>(&self, lanes: &Lanes, lane: usize, points: &'p [ContactPoint]) -> (u32, u32, Pose, &'p [ContactPoint]) {
        let a = self.a.get(lane).copied().unwrap_or(STILL);
        let b = self.b.get(lane).copied().unwrap_or(STILL);
        let still = lanes.still.get(lane).copied().unwrap_or_default();
        let first = lanes.first.get(lane).copied().unwrap_or(0);
        let count = self.count.get(lane).and_then(|&c| usize::try_from(c).ok()).unwrap_or(0).min(MAX_POINTS);
        (a, b, still, points.get(first..first + count).unwrap_or(&[]))
    }

    /// Sets the bodies' inverse masses and inertias and the points' kept impulses for the step, from the bodies at
    /// its first substep, then the anchors for that substep, then the effective masses. Each value is gathered
    /// lane by lane into an array and made a vector once.
    pub(crate) fn prepare(&mut self, lanes: &Lanes, mass: &[BodyMass], points: &[ContactPoint], h: f64) {
        let mut inv_mass = [[0.0; LANES]; 2];
        let mut inv_inertia = [[kn_math::DMat3::ZERO; LANES]; 2];
        let mut kept = [[[0.0; LANES]; 3]; MAX_POINTS];
        for lane in 0..LANES {
            let (a, b, _, found) = self.lane(lanes, lane, points);
            for ((i, im), ii) in [a, b].into_iter().zip(&mut inv_mass).zip(&mut inv_inertia) {
                let m = body(i, mass);
                if let (Some(im), Some(ii)) = (im.get_mut(lane), ii.get_mut(lane)) {
                    (*im, *ii) =
                        (m.map_or(0.0, BodyMass::inv_mass), m.map_or(kn_math::DMat3::ZERO, BodyMass::inv_inertia));
                }
            }
            for (k, p) in kept.iter_mut().zip(found) {
                for (row, v) in k.iter_mut().zip([p.lambda_n, p.lambda_t[0], p.lambda_t[1]]) {
                    if let Some(x) = row.get_mut(lane) {
                        *x = v;
                    }
                }
            }
        }
        self.inv_mass = inv_mass.map(Wide::new);
        self.inv_inertia = inv_inertia.map(WSym::new);
        for (q, k) in self.points.iter_mut().zip(kept) {
            q.lambda = k.map(Wide::new);
        }
        self.refresh(lanes, mass, points, h);
        let (ims, threshold, one) = (self.inv_mass[0] + self.inv_mass[1], Wide::splat(NO_RESPONSE), Wide::splat(1.0));
        let dirs = self.dirs();
        let (used, inv_inertia) = (self.used(), self.inv_inertia);
        for q in self.points.iter_mut().take(used) {
            for (m, d) in q.mass.iter_mut().zip(dirs) {
                let (ca, cb) = (q.ra.cross(d), q.rb.cross(d));
                let k = ims + ca.dot(inv_inertia[0].mul(ca)) + cb.dot(inv_inertia[1].mul(cb));
                *m = Wide::select(k.gt(threshold), one.over(k), Wide::ZERO);
            }
        }
    }

    /// Sets each point's anchors, start separation and drifts from the bodies' poses and free motion at the
    /// substep's start, keeping the masses and the impulses.
    pub(crate) fn refresh(&mut self, lanes: &Lanes, mass: &[BodyMass], points: &[ContactPoint], h: f64) {
        let mut drifts = [[DVec3::ZERO; LANES]; 4];
        let mut anchors = [[[DVec3::ZERO; LANES]; 2]; MAX_POINTS];
        let mut s0 = [[0.0; LANES]; MAX_POINTS];
        let normals = self.n.lanes();
        for (lane, n) in normals.into_iter().enumerate() {
            let (a, b, still, found) = self.lane(lanes, lane, points);
            let (pa, ma) = side(a, still, mass);
            let (pb, mb) = side(b, still, mass);
            let zero = (DVec3::ZERO, DVec3::ZERO);
            let (da, dta) = ma.map_or(zero, |m| m.drift(h));
            let (db, dtb) = mb.map_or(zero, |m| m.drift(h));
            for (slot, v) in drifts.iter_mut().zip([da, dta, db, dtb]) {
                if let Some(x) = slot.get_mut(lane) {
                    *x = v;
                }
            }
            for ((r, s), p) in anchors.iter_mut().zip(&mut s0).zip(found) {
                let (ra, rb) = (pa.rotation * p.local_a, pb.rotation * p.local_b);
                let [ras, rbs] = r;
                if let (Some(x), Some(y), Some(z)) = (ras.get_mut(lane), rbs.get_mut(lane), s.get_mut(lane)) {
                    (*x, *y, *z) = (ra, rb, (pb.position + rb - pa.position - ra).dot(n));
                }
            }
        }
        let [ea, eta, eb, etb] = drifts.map(WVec::new);
        let dirs = self.dirs();
        let used = self.used();
        for ((q, [ra, rb]), s) in self.points.iter_mut().zip(anchors).zip(s0).take(used) {
            (q.ra, q.rb, q.s0) = (WVec::new(ra), WVec::new(rb), Wide::new(s));
            for (drift, d) in q.drift.iter_mut().zip(dirs) {
                let (ca, cb) = (q.ra.cross(d), q.rb.cross(d));
                *drift = d.dot(eb - ea) + etb.dot(cb) - eta.dot(ca);
            }
        }
    }

    /// Lane `lane`'s point `k`'s impulses: normal, then friction.
    pub(crate) fn impulses(&self, lane: usize, k: usize) -> Option<(f64, [f64; 2])> {
        let [n, t1, t2] = self.points.get(k)?.lambda;
        Some((n.lane(lane), [t1.lane(lane), t2.lane(lane)]))
    }
}

/// A packed body's mass, if the index names one.
fn body(i: u32, mass: &[BodyMass]) -> Option<&BodyMass> {
    if i == STILL { None } else { usize::try_from(i).ok().and_then(|i| mass.get(i)) }
}

/// A side's pose at the substep's start and its mass, or its still pose.
fn side(i: u32, still: Pose, mass: &[BodyMass]) -> (Pose, Option<&BodyMass>) {
    match body(i, mass) {
        Some(m) => (m.start(), Some(m)),
        None => (still, None),
    }
}

/// The friction directions of a contact normal: any two unit vectors square to it and to each other, the same
/// for the same normal.
pub(crate) fn tangents(n: DVec3) -> [DVec3; 2] {
    let t1 = n.any_orthonormal_vector();
    [t1, n.cross(t1)]
}
