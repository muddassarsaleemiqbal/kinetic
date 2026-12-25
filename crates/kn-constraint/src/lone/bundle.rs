//! The packed solver's contact constraints, four to a bundle: up to four points between two bodies sharing one
//! normal, one constraint a lane ([`LANES`]), stored lane by lane (structure of arrays) so the passes work them all
//! at once (Box2D v3's wide contact constraints; Catto, "Solver2D", 2024). The constraints of a bundle are of one
//! colour, so no two share a body.
//!
//! Each constraint is worked in its own contact frame `F = (n, t1, t2)`, the normal and the friction directions:
//! its anchors are kept as their parts along those axes, and each side's inverse inertia as `K = Fᵀ I⁻¹ F`, fixed
//! for the step as Box2D v3 fixes a contact's masses. A row's direction is then an axis `e_j`, so its angular term
//! `r × e_j` is two of the anchor's parts, its response `K (r × e_j)` two columns of `K`, and its speed along the
//! row one part of the velocities: a frame is orthonormal, so every dot product is the world one (Erleben,
//! *Stable, Robust, and Versatile Multibody Dynamics Animation*, 2004, works contacts in their frames too). In
//! world axes each row formed two cross products and two inertia products every pass, half the passes' work.
//! The rows' terms are formed in each pass from the anchors and `K`, in registers: storing them made a constraint
//! 1.7 KB, and with ten threads the passes waited on memory.

use kn_math::DVec3;

use super::STILL;
use super::state::{BodyMass, Swing};
use super::wide::{Frame, LANES, Mask, WSym, WVec, Wide, part, part_mut};
use crate::solve::Soft;
use kn_body::{BodyEntry, Pose};
use kn_contact::ContactPoint;

/// The most points in one constraint: a manifold's, all of them (the narrow phase keeps at most eight, `kn-contact`),
/// so that the relaxing pass settles them together. A pair split into constraints of four settled each against the
/// other's last impulses, once a pass, and the second reopened the first's points (the round 16 review, finding 5).
pub(crate) const MAX_POINTS: usize = 8;
/// Below this `Σ m⁻¹ + (r × d) · I⁻¹ (r × d)` a row has nothing to move and no effective mass.
const NO_RESPONSE: f64 = 1e-12;

/// One contact point in each lane.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Point {
    /// The anchors relative to each body's centre of mass at the substep's start, as parts along the contact frame's
    /// axes, their parts along the normal moved to the level both sides' rows act at (`kn_contact::shared_point`,
    /// `Bundle::refresh`).
    pub(crate) ra: WVec,
    pub(crate) rb: WVec,
    /// The separation at the substep's start, ...
    pub(crate) s0: Wide,
    /// ... the anchors' gap along the two friction directions where a side is round (zero between flat sides) ...
    pub(crate) gap: [Wide; 2],
    /// ... and the share of the gap from a's anchor to the point both sides' rows act at: the arms less their shares
    /// of it are the anchors' own (`Bundle::separations`).
    pub(crate) share: Wide,
    /// Each side's radius of curvature at the point (`ContactPoint::round`): a round side's separation moves with its
    /// centre of curvature, `r ∓ ρ n`, not with its anchor.
    pub(crate) round: [Wide; 2],
    /// The normal row's effective mass `1 / (Σ m⁻¹ + (r × n) · I⁻¹ (r × n))` (0 if nothing moves), ...
    pub(crate) mass: Wide,
    /// ... how far the bodies' free motion over the substep moves the point along the row beyond what their end
    /// velocities give, its rotation taken whole ([`Swing`]), ...
    pub(crate) drift: [Wide; 3],
    /// ... and accumulated impulse.
    pub(crate) lambda: [Wide; 3],
}

/// Each axis of the contact frame (0 the normal, 1 and 2 the friction directions) with the two others after it.
pub(crate) const AXES: [(usize, usize, usize); 3] = [(0, 1, 2), (1, 2, 0), (2, 0, 1)];

/// A row's angular term on one side, `r × e_j` for the row along axis `j`: in a right-handed frame only its parts
/// `k` and `l` (the axes after `j`) are not zero, and they are `r_l` and `−r_k`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Arm {
    k: usize,
    l: usize,
    ck: Wide,
    cl: Wide,
}

impl Arm {
    #[inline(always)]
    pub(crate) fn new(r: &WVec, (_, k, l): (usize, usize, usize)) -> Self {
        Self { k, l, ck: part(r, l), cl: -part(r, k) }
    }

    /// `w · (r × e_j)`.
    #[inline(always)]
    pub(crate) fn dot(&self, w: &WVec) -> Wide {
        part(w, self.k) * self.ck + part(w, self.l) * self.cl
    }

    /// The two parts of `r × e_j` that are not zero, `k` and `l`.
    #[inline(always)]
    pub(crate) fn parts(&self) -> [Wide; 2] {
        [self.ck, self.cl]
    }

    /// `r × e_j` as a vector (its two parts not zero, `k` and `l`).
    #[inline(always)]
    pub(crate) fn vector(&self) -> WVec {
        let mut v = WVec::ZERO;
        *part_mut(&mut v, self.k) = self.ck;
        *part_mut(&mut v, self.l) = self.cl;
        v
    }

    /// The response `K (r × e_j)`: two columns of `K`.
    #[inline(always)]
    pub(crate) fn response(&self, inv_inertia: &WSym) -> WVec {
        inv_inertia.col(self.k).scale(self.ck) + inv_inertia.col(self.l).scale(self.cl)
    }
}

/// What a lane needs to be filled in: its bodies, its still side's pose, and its points.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Head {
    pub(crate) a: u32,
    pub(crate) b: u32,
    /// The bodies the contact is on (a composite's rider, or the body that is its link).
    pub(crate) bodies: [u32; 2],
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
    /// Each lane's two bodies ([`Head::bodies`]).
    pub(crate) bodies: [[u32; 2]; LANES],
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
    /// Each side's inverse mass and inverse inertia in the contact frame, `Fᵀ I⁻¹ F` (zero for a still side), for
    /// the step.
    pub(crate) inv_mass: [Wide; 2],
    pub(crate) inv_inertia: [WSym; 2],
    /// The step's world normal, from a to b, and its friction directions.
    pub(crate) n: WVec,
    pub(crate) t: [WVec; 2],
    pub(crate) points: [Point; MAX_POINTS],
    /// How many sweeps of its last relaxing pass each lane took, for placing the lanes at the next layout.
    pub(crate) sweeps: [u8; LANES],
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
            gap: [Wide::ZERO; 2],
            share: Wide::ZERO,
            mass: Wide::ZERO,
            drift: [Wide::ZERO; 3],
            round: [Wide::ZERO; 2],
            lambda: [Wide::ZERO; 3],
        }; MAX_POINTS],
        sweeps: [0; LANES],
    };

    /// The most points any lane has.
    pub(crate) fn used(&self) -> usize {
        self.count.iter().map(|&c| usize::try_from(c).unwrap_or(0)).max().unwrap_or(0).min(MAX_POINTS)
    }

    /// The lanes that have a point `k`.
    pub(crate) fn has(&self, k: usize) -> Mask {
        Mask::from_flags(self.count.map(|c| usize::try_from(c).is_ok_and(|c| k < c)))
    }

    /// The contact frame: the normal and the friction directions.
    pub(crate) fn frame(&self) -> Frame {
        let [t1, t2] = self.t;
        Frame { n: self.n, t1, t2 }
    }

    /// Writes each lane's head (or empties it); the points are filled in by [`Bundle::prepare`].
    pub(crate) fn set_heads(&mut self, lanes: &mut Lanes, heads: [Option<&Head>; LANES]) {
        let empty = Head {
            a: STILL,
            b: STILL,
            bodies: [STILL; 2],
            still: Pose::IDENTITY,
            first: 0,
            count: 0,
            friction: 0.0,
            n: DVec3::Y,
        };
        let h = heads.map(|h| *h.unwrap_or(&empty));
        self.a = h.map(|h| h.a);
        self.b = h.map(|h| h.b);
        self.count = h.map(|h| u32::try_from(h.count).unwrap_or(0));
        lanes.first = h.map(|h| h.first);
        lanes.still = h.map(|h| h.still);
        lanes.bodies = h.map(|h| h.bodies);
        self.friction = Wide::new(h.map(|h| h.friction));
        let n = h.map(|h| h.n);
        let t = n.map(tangents);
        self.n = WVec::new(n);
        self.t = [WVec::new(t.map(|[t1, _]| t1)), WVec::new(t.map(|[_, t2]| t2))];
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
    pub(crate) fn prepare(
        &mut self,
        lanes: &Lanes,
        (mass, bodies): (&[BodyMass], &[BodyEntry]),
        points: &[ContactPoint],
        (h, soft): (f64, Soft),
    ) {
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
                let [lambda_t1, lambda_t2] = p.lambda_t;
                for (row, v) in k.iter_mut().zip([p.lambda_n, lambda_t1, lambda_t2]) {
                    if let Some(x) = row.get_mut(lane) {
                        *x = v;
                    }
                }
            }
        }
        let frame = self.frame();
        self.inv_mass = inv_mass.map(Wide::new);
        self.inv_inertia = inv_inertia.map(|m| WSym::new(m).in_frame(&frame));
        let used = self.used();
        for (q, k) in self.points.iter_mut().zip(kept).take(used) {
            q.lambda = k.map(Wide::new);
        }
        self.refresh(lanes, (mass, bodies), points, (h, soft));
    }

    /// Sets each point's anchors, start separation and drifts from the bodies' poses and free motion at the
    /// substep's start, and their effective masses from those anchors, keeping the impulses. A composite's anchors are on its riders, each point
    /// given in its own body's frame: they are brought to the link's centre of mass by the rider's pose in it.
    pub(crate) fn refresh(
        &mut self,
        lanes: &Lanes,
        (mass, bodies): (&[BodyMass], &[BodyEntry]),
        points: &[ContactPoint],
        (h, soft): (f64, Soft),
    ) {
        // Each lane's sides once: their poses at the substep's start (a composite's rider's, in its link), their
        // free motion's swing, and its points. The points are then filled one place at a time across the lanes, so the
        // work is the points used, not the room for them.
        let normals = self.n.lanes();
        let sides: [_; LANES] = core::array::from_fn(|lane| {
            let (a, b, still, found) = self.lane(lanes, lane, points);
            let (pa, ma) = side(a, still, mass);
            let (pb, mb) = side(b, still, mass);
            let swing = |m: Option<&BodyMass>| m.map_or(Swing::NONE, |m| m.swing(h));
            let [body_a, body_b] = lanes.bodies.get(lane).copied().unwrap_or([STILL; 2]);
            let rider = |link: Pose, m: Option<&BodyMass>, body: u32| match m {
                Some(m) if m.composite => {
                    usize::try_from(body).ok().and_then(|i| bodies.get(i)).map_or(link, |e| e.pose_in(link))
                }
                _ => link,
            };
            let (qa, qb) = (rider(pa, ma, body_a), rider(pb, mb, body_b));
            (pa, pb, qa, qb, swing(ma), swing(mb), found, (ma, mb))
        });
        let grip = Grip::new(soft, h);
        let frame = self.frame();
        let used = self.used();
        for (k, q) in self.points.iter_mut().enumerate().take(used) {
            let (mut ras, mut rbs, mut drifts) = ([DVec3::ZERO; LANES], [DVec3::ZERO; LANES], [DVec3::ZERO; LANES]);
            let mut gaps = [DVec3::ZERO; LANES];
            let (mut s0, mut oa, mut ob) = ([0.0; LANES], [0.0; LANES], [0.0; LANES]);
            for (lane, ((pa, pb, qa, qb, sa, sb, found, (ma, mb)), n)) in sides.iter().zip(normals).enumerate() {
                let Some(p) = found.get(k) else { continue };
                let (ra, rb) = p.arms(qa.rotation, qb.rotation);
                let (ra, rb) = (ra + (qa.position - pa.position), rb + (qb.position - pb.position));
                // A round side's contact moves with its centre of curvature, which no turn swings round the contact
                // (`Swing::round_at`); a flat side's is a material point.
                let drift = |s: &Swing, r: DVec3, rho: f64, out: DVec3| {
                    if rho == 0.0 { s.at(r) } else { s.round_at(r + out * rho, r) }
                };
                let [rho_a, rho_b] = p.round;
                if let (Some(x), Some(y), Some(z), Some(e), Some(u), Some(w), Some(g)) = (
                    ras.get_mut(lane),
                    rbs.get_mut(lane),
                    s0.get_mut(lane),
                    drifts.get_mut(lane),
                    oa.get_mut(lane),
                    ob.get_mut(lane),
                    gaps.get_mut(lane),
                ) {
                    let gap = pb.position + rb - pa.position - ra;
                    (*x, *y, *z) = (ra, rb, gap.dot(n));
                    *g = if p.round == [0.0; 2] { DVec3::ZERO } else { gap };
                    *e = drift(sb, rb, rho_b, n) - drift(sa, ra, rho_a, -n);
                    if p.anchored && p.round == [0.0; 2] {
                        let rest = yields(p.friction(), [*ma, *mb], [ra, rb]) * grip.give;
                        let rest = rest.clamp_length_max(MOST_GIVE);
                        *e += anchor_pull(p, (qa, qb), n, rest, grip);
                    }
                    (*u, *w) = (rho_a, rho_b);
                }
            }
            // Both sides' rows act at one point (`kn_contact::shared_point`): at each side's own anchor, the contact's
            // depth apart, a friction impulse was a couple that turned the pair from nothing (issue #43). Between flat
            // sides it is only along the normal, each keeping its anchor's place across it; a round side's anchor is
            // where it touches now (`ContactPoint::arms`), so toward one it is that point. The normal rows read no
            // part of the arms along the normal (`Arm`); the separations are the anchors' own (`Bundle::separations`).
            let shares = core::array::from_fn(|lane| {
                sides.get(lane).and_then(|x| x.6.get(k)).map_or(0.5, |p| kn_contact::shared_point(p.round))
            });
            let (share, s0, g) = (Wide::new(shares), Wide::new(s0), frame.to(WVec::new(gaps)));
            let rest = Wide::splat(1.0) - share;
            (q.ra, q.rb, q.s0, q.share, q.gap) =
                (frame.to(WVec::new(ras)), frame.to(WVec::new(rbs)), s0, share, [g.y, g.z]);
            q.ra = WVec { x: q.ra.x + s0 * share, y: q.ra.y + g.y * share, z: q.ra.z + g.z * share };
            q.rb = WVec { x: q.rb.x - s0 * rest, y: q.rb.y - g.y * rest, z: q.rb.z - g.z * rest };
            q.round = [Wide::new(oa), Wide::new(ob)];
            let d = frame.to(WVec::new(drifts));
            q.drift = [d.x, d.y, d.z];
        }
        // The effective masses from these anchors and the step's inertias, the rows the passes apply: kept from the
        // first substep's anchors, a body turned since read its rows' diagonals wrong, and a row whose diagonal had
        // grown past twice the kept one swung between its answer's overshoot and none from sweep to sweep (the round
        // 16 review, finding 9).
        let [im_a, im_b] = self.inv_mass;
        let (ims, threshold, one) = (im_a + im_b, Wide::splat(NO_RESPONSE), Wide::splat(1.0));
        let [ka, kb] = self.inv_inertia;
        let [normal, ..] = AXES;
        for q in self.points.iter_mut().take(used) {
            let (a, b) = (Arm::new(&q.ra, normal), Arm::new(&q.rb, normal));
            let k = ims + a.dot(&a.response(&ka)) + b.dot(&b.response(&kb));
            q.mass = Wide::select(k.gt(threshold), one.over(k), Wide::ZERO);
        }
    }

    /// Lane `lane`'s point `k`'s impulses: normal, then friction.
    pub(crate) fn impulses(&self, lane: usize, k: usize) -> Option<(f64, [f64; 2])> {
        let [n, t1, t2] = self.points.get(k)?.lambda;
        Some((n.lane(lane), [t1.lane(lane), t2.lane(lane)]))
    }
}

/// How a sticking point is drawn back to its anchors in the biased pass: as a spring and damper across the contact as soft as the one that holds it apart
/// (`soft`), so that where a load can go by a contact's push or by another's friction the two share it.
///
/// Drawn back rigidly, at whatever force it took, friction carried all of it: two cards leaning on one another under a flat one
/// were held apart by its grip on their tops and not by each other, and once they no longer pressed nothing kept them from swaying together (§1580). A grain's
/// contact is about as stiff across as along (Mindlin, "Compliance of elastic bodies in contact", *Journal of Applied Mechanics* 16,
/// 1949: `2 (1 − ν) / (2 − ν)` of it), and a point's sticking anchor is that spring (Cundall and Strack, 1979).
#[derive(Clone, Copy)]
struct Grip {
    /// The share of the error it takes back over the substep.
    share: f64,
    /// How far from its anchors it rests, by the friction it carried and one over its mass, m.
    give: f64,
}

impl Grip {
    fn new(soft: Soft, h: f64) -> Self {
        let give = soft.impulse_scale / (soft.mass_scale * soft.bias_rate);
        // The friction it rests by is the last step's, which follows the pull by one substep.
        let late = soft.impulse_scale / soft.mass_scale;
        Self { share: h * soft.bias_rate * kn_math::det::min(1.0, LATE / late), give }
    }
}

/// The pull reads the friction of the step before, and so is late by one: it answers a newton of it by `1 / (h ω (2 ζ + h ω))` newtons the other way, which
/// at a fine step would be more than the newton itself, and swing. It is held to this much, an eighth, as the points of a patch answer together.
const LATE: f64 = 0.125;

/// The farthest from its anchors a sticking point may rest, m: half of where it lets them go (`kn-physics`, `world/anchors.rs`, `DETACH`). A light body
/// under a heavy load would rest beyond that, and creep from anchor to anchor.
const MOST_GIVE: f64 = 5e-4;

/// The most an anchor's pull may move a point in one substep, m: half a metre a second at 240 Hz. A pull never
/// exceeds what the point's friction may give, as its rows stay clamped to their cone.
const ANCHOR_STEP: f64 = 0.5 / 240.0;

/// How far the biased pass moves a sticking point back over the substep, folded into its friction rows' drift (the relaxing pass, which sets
/// the velocities, never sees it): [`Grip::share`] of its anchor error in the tangent plane, `(x_b − x_a) − n ((x_b − x_a) · n)` for its two anchors' places
/// now, beyond where its friction holds it at rest. A round side rolls, its contact moving over it, and has none.
fn anchor_pull(p: &ContactPoint, (qa, qb): (&Pose, &Pose), n: DVec3, rest: DVec3, grip: Grip) -> DVec3 {
    let [sa, sb] = p.stick;
    let d = (qb.position + qb.rotation * sb) - (qa.position + qa.rotation * sa);
    let c = (d - n * d.dot(n) + rest) * grip.share;
    let len = c.length();
    if len > ANCHOR_STEP { c * (ANCHOR_STEP / len) } else { c }
}

/// What a push `f` across a contact moves its two sides, their masses `sides` and arms `arms`, apart by along itself.
fn yields(f: DVec3, sides: [Option<&BodyMass>; 2], arms: [DVec3; 2]) -> DVec3 {
    let Some(t) = f.try_normalize() else { return DVec3::ZERO };
    let one = |(m, r): (Option<&BodyMass>, DVec3)| {
        m.map_or(0.0, |m| {
            let turn = r.cross(t);
            m.inv_mass() + turn.dot(m.inv_inertia() * turn)
        })
    };
    f * sides.into_iter().zip(arms).map(one).sum::<f64>()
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

/// The friction directions of a contact normal (`kn_contact::tangents`).
pub(crate) fn tangents(n: DVec3) -> [DVec3; 2] {
    kn_contact::tangents(n)
}
