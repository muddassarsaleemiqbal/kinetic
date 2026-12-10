//! The lone bodies' contact constraints: which touching pairs the packed solver takes, its constraints of up to
//! four points, their colours, and each substep's anchors and effective masses.

use kn_math::{DMat3, DVec3};

use super::state::BodyMass;
use rayon::prelude::*;

use super::{Lone, STILL};
use crate::pose::Pose;
use crate::world::{ContactPoint, JointPlace, Place, World};

/// The most points in one constraint; a pair with more gets several (Rapier does the same).
pub(crate) const MAX_POINTS: usize = 4;
/// Colours tried before a constraint goes to the overflow colour, which is solved in order on one thread.
const COLOURS: u32 = 48;

/// One row of a contact point, along a direction `d` (the normal, or a friction direction), with its angular
/// terms on each side, `r × d`, and their responses, `I⁻¹ (r × d)`, formed once a substep: every pass then needs
/// only dot products and scaled sums, and never the bodies' inertia.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Row {
    pub(crate) ca: DVec3,
    pub(crate) cb: DVec3,
    pub(crate) ia: DVec3,
    pub(crate) ib: DVec3,
    /// The effective mass, `1 / (Σ m⁻¹ + (r × d) · I⁻¹ (r × d))`, or 0 if nothing moves.
    pub(crate) mass: f64,
    pub(crate) lambda: f64,
    /// How far the bodies' free motion over the substep moves the point along `d` beyond what their end velocities
    /// give, `J ε` ([`BodyMass::drift`]).
    pub(crate) drift: f64,
}

/// One contact point in the packed solver: its anchors, start separation and three rows.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Point {
    /// The anchors relative to each body's centre of mass at the substep's start, in world axes.
    pub(crate) ra: DVec3,
    pub(crate) rb: DVec3,
    /// The separation at the substep's start.
    pub(crate) s0: f64,
    /// The normal row, then the two friction rows.
    pub(crate) rows: [Row; 3],
}

/// A packed contact constraint: up to four points between two bodies, sharing one normal.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Constraint {
    /// Each side's packed body, or [`STILL`].
    pub(crate) a: u32,
    pub(crate) b: u32,
    /// How many points.
    pub(crate) count: u32,
    /// The first point's index in the contact set.
    pub(crate) first: usize,
    pub(crate) friction: f64,
    /// Each side's inverse mass (0 for a still side), for the substep.
    pub(crate) inv_mass: [f64; 2],
    /// The step's world normal, from a to b, and its friction directions.
    pub(crate) n: DVec3,
    pub(crate) t: [DVec3; 2],
    pub(crate) points: [Point; MAX_POINTS],
}

impl Constraint {
    /// The points in use.
    pub(crate) fn used(&self) -> usize {
        usize::try_from(self.count).unwrap_or(0).min(MAX_POINTS)
    }
}

/// A constraint before its points are filled in: what the colouring needs.
#[derive(Clone, Copy, Debug)]
struct Head {
    a: u32,
    b: u32,
    still: Pose,
    first: usize,
    count: usize,
    friction: f64,
    n: DVec3,
}

/// What a side of a touching pair is to the solvers.
enum Role {
    Still(Pose),
    Lone(u32),
    General,
}

impl World {
    fn role(&self, body: usize, lone: &Lone) -> Role {
        match self.bodies.get(body).map(|b| b.place) {
            Some(Place::Static(s)) => Role::Still(self.statics.get(s).copied().unwrap_or_default()),
            Some(Place::Link { tree, link }) => match self.trees.get(tree) {
                Some(t) if t.asleep => Role::Still(t.links.get(link).map_or(Pose::IDENTITY, |l| l.pose)),
                Some(_) => match lone.index.get(tree).copied() {
                    Some(i) if i != STILL => Role::Lone(i),
                    _ => Role::General,
                },
                None => Role::Still(Pose::IDENTITY),
            },
            _ => Role::Still(Pose::IDENTITY),
        }
    }

    /// Sorts the step's touching pairs between the packed solver (lone bodies against lone, still or static ones)
    /// and the general one, packs the former's constraints, and colours them.
    pub(crate) fn plan_lone(&mut self) {
        let mut lone = core::mem::take(&mut self.lone);
        lone.index.clear();
        lone.index.resize(self.trees.len(), STILL);
        lone.trees.clear();
        lone.general_trees.clear();
        lone.shared.clear();
        for (ti, t) in self.trees.iter().enumerate() {
            if t.asleep || t.links.is_empty() {
                continue;
            }
            if t.is_lone() {
                if let (Some(slot), Ok(i)) = (lone.index.get_mut(ti), u32::try_from(lone.trees.len())) {
                    *slot = i;
                }
                lone.trees.push(ti);
            } else {
                lone.general_trees.push(ti);
            }
        }
        lone.general.clear();
        let mut heads = Vec::new();
        let mut first = 0;
        for (pi, pair) in self.contacts.pairs().iter().enumerate() {
            let points = self.contacts.points_of(pair);
            let (count, friction) = (points.len(), points.first().map_or(0.0, |p| p.friction));
            match (self.role(pair.a, &lone), self.role(pair.b, &lone)) {
                (ra @ Role::General, rb) | (ra, rb @ Role::General) => {
                    lone.general.push(pi);
                    for r in [ra, rb] {
                        if let Role::Lone(i) = r
                            && let Ok(i) = usize::try_from(i)
                        {
                            lone.shared.push(i);
                        }
                    }
                }
                (Role::Still(_), Role::Still(_)) => {}
                (ra, rb) => {
                    let side = |r: &Role| match *r {
                        Role::Lone(i) => (i, Pose::IDENTITY),
                        Role::Still(p) => (STILL, p),
                        Role::General => (STILL, Pose::IDENTITY),
                    };
                    let ((a, pa), (b, pb)) = (side(&ra), side(&rb));
                    let still = if a == STILL { pa } else { pb };
                    // Runs of points sharing a normal (one manifold), at most four to a constraint.
                    let mut k = 0;
                    while let Some(p) = points.get(k) {
                        let same = points
                            .get(k..)
                            .map_or(0, |r| r.iter().take(MAX_POINTS).take_while(|q| q.normal == p.normal).count());
                        let n = same.max(1);
                        heads.push(Head { a, b, still, first: first + k, count: n, friction, n: p.normal });
                        k += n;
                    }
                }
            }
            first += count;
        }
        // A loop joint's rows are the general solver's, on whichever bodies it joins.
        for j in self.joints.iter().filter(|j| j.place == JointPlace::Loop) {
            for body in [j.parent, j.child] {
                if let Role::Lone(i) = self.role(body, &lone)
                    && let Ok(i) = usize::try_from(i)
                {
                    lone.shared.push(i);
                }
            }
        }
        lone.shared.sort_unstable();
        lone.shared.dedup();
        lone.colour(&heads, self.contacts.point_count());
        self.lone = lone;
    }
}

impl Lone {
    /// Greedy colouring: each constraint takes the lowest colour neither of its bodies has yet, so no colour has
    /// two constraints on one body and a colour's constraints can be solved at once (Catto, "Solver2D", 2024, and
    /// Box2D v3's graph colouring). Constraints are then grouped by colour, keeping their order within it. It runs
    /// in order on one thread, so the colours never depend on the thread count.
    fn colour(&mut self, heads: &[Head], points: usize) {
        let mut used = vec![0_u64; self.trees.len()];
        let mask = |used: &[u64], i: u32| usize::try_from(i).ok().and_then(|i| used.get(i)).copied().unwrap_or(0);
        let mut colour_of = Vec::with_capacity(heads.len());
        let mut counts = vec![0_usize; usize::try_from(COLOURS).unwrap_or(0) + 1];
        for c in heads {
            let taken = mask(&used, c.a) | mask(&used, c.b);
            let colour = (!taken).trailing_zeros().min(COLOURS);
            if colour < COLOURS {
                for i in [c.a, c.b] {
                    if let Some(m) = usize::try_from(i).ok().and_then(|i| used.get_mut(i)) {
                        *m |= 1_u64 << colour;
                    }
                }
            }
            let colour = usize::try_from(colour).unwrap_or(0);
            colour_of.push(colour);
            if let Some(n) = counts.get_mut(colour) {
                *n += 1;
            }
        }
        // A counting sort by colour, stable.
        let mut starts = Vec::with_capacity(counts.len());
        let mut at = 0;
        for &n in &counts {
            starts.push(at);
            at += n;
        }
        self.colours = starts.iter().zip(&counts).filter(|(_, n)| **n > 0).map(|(&s, &n)| (s, s + n)).collect();
        self.overflow = counts.last().copied().unwrap_or(0) > 0;
        let mut order = vec![0_usize; heads.len()];
        for (i, &colour) in colour_of.iter().enumerate() {
            if let Some(slot) = starts.get_mut(colour) {
                if let Some(dst) = order.get_mut(*slot) {
                    *dst = i;
                }
                *slot += 1;
            }
        }
        // The constraints are kept from step to step and only their heads written here: their points are all
        // set by `prepare`, and building them afresh wrote some 17 MB a step for a 10,000-box pile.
        let empty = Constraint {
            a: STILL,
            b: STILL,
            count: 0,
            first: 0,
            friction: 0.0,
            inv_mass: [0.0; 2],
            n: DVec3::Y,
            t: tangents(DVec3::Y),
            points: [Point::default(); MAX_POINTS],
        };
        self.constraints.resize(heads.len(), empty);
        self.stills.resize(heads.len(), Pose::IDENTITY);
        self.constraints
            .par_iter_mut()
            .zip(self.stills.par_iter_mut())
            .zip(order.par_iter())
            .with_min_len(256)
            .for_each(|((c, still), &i)| {
                if let Some(h) = heads.get(i) {
                    (c.a, c.b, c.first, c.friction, c.n, c.t) = (h.a, h.b, h.first, h.friction, h.n, tangents(h.n));
                    c.count = u32::try_from(h.count).unwrap_or(0);
                    *still = h.still;
                }
            });
        // Each contact point's constraint and place in it, for keeping the impulses.
        self.slots.clear();
        self.slots.resize(points, STILL);
        for (ci, c) in self.constraints.iter().enumerate() {
            for k in 0..c.used() {
                if let (Some(slot), Ok(v)) = (self.slots.get_mut(c.first + k), u32::try_from(ci * MAX_POINTS + k)) {
                    *slot = v;
                }
            }
        }
    }
}

/// A side's pose at the substep's start and its mass, or its still pose.
fn side(i: u32, still: Pose, mass: &[BodyMass]) -> (Pose, Option<&BodyMass>) {
    match usize::try_from(i).ok().and_then(|i| mass.get(i)) {
        Some(m) if i != STILL => (m.start, Some(m)),
        _ => (still, None),
    }
}

/// The friction directions of a contact normal: any two unit vectors square to it and to each other, the same
/// for the same normal.
pub(crate) fn tangents(n: DVec3) -> [DVec3; 2] {
    let t1 = n.any_orthonormal_vector();
    [t1, n.cross(t1)]
}

impl Constraint {
    /// Sets the rows (their angular terms and effective masses, and the impulses kept with the contact points) for
    /// the step, from the bodies' poses at its first substep, then the anchors for that substep. The rows are kept through the step's substeps, as Box2D v3 keeps
    /// a contact's anchors and masses fixed in world axes for the step (Catto, "Solver2D", 2024): forming them
    /// every substep cost more than a solving pass.
    pub(crate) fn prepare(&mut self, mass: &[BodyMass], still: Pose, points: &[ContactPoint], h: f64) {
        let (pa, ma) = side(self.a, still, mass);
        let (pb, mb) = side(self.b, still, mass);
        let inv = |m: Option<&BodyMass>| m.map_or((0.0, DMat3::ZERO), |m| (m.inv_mass, m.inv_inertia));
        let ((ima, iia), (imb, iib)) = (inv(ma), inv(mb));
        self.inv_mass = [ima, imb];
        let dirs = [self.n, self.t[0], self.t[1]];
        let found = points.get(self.first..self.first + self.used()).unwrap_or(&[]);
        for (q, p) in self.points.iter_mut().zip(found) {
            let (ra, rb) = (pa.rotation * p.local_a, pb.rotation * p.local_b);
            let kept = [p.lambda_n, p.lambda_t[0], p.lambda_t[1]];
            for ((row, d), lambda) in q.rows.iter_mut().zip(dirs).zip(kept) {
                let (ca, cb) = (ra.cross(d), rb.cross(d));
                let (ia, ib) = (iia * ca, iib * cb);
                let k = ima + imb + ca.dot(ia) + cb.dot(ib);
                *row = Row { ca, cb, ia, ib, mass: if k > 1e-12 { 1.0 / k } else { 0.0 }, lambda, drift: 0.0 };
            }
        }
        self.refresh(mass, still, points, h);
    }

    /// Sets each point's anchors, start separation and drifts from the bodies' poses and free motion at the
    /// substep's start, keeping the rows and the impulses.
    pub(crate) fn refresh(&mut self, mass: &[BodyMass], still: Pose, points: &[ContactPoint], h: f64) {
        let (pa, ma) = side(self.a, still, mass);
        let (pb, mb) = side(self.b, still, mass);
        let zero = (DVec3::ZERO, DVec3::ZERO);
        let ((ea, eta), (eb, etb)) = (ma.map_or(zero, |m| m.drift(h)), mb.map_or(zero, |m| m.drift(h)));
        let dirs = [self.n, self.t[0], self.t[1]];
        let found = points.get(self.first..self.first + self.used()).unwrap_or(&[]);
        for (q, p) in self.points.iter_mut().zip(found) {
            let (ra, rb) = (pa.rotation * p.local_a, pb.rotation * p.local_b);
            q.s0 = (pb.position + rb - pa.position - ra).dot(self.n);
            (q.ra, q.rb) = (ra, rb);
            for (row, d) in q.rows.iter_mut().zip(dirs) {
                row.drift = d.dot(eb - ea) + etb.dot(row.cb) - eta.dot(row.ca);
            }
        }
    }

    /// Point `k`'s impulses: normal, then friction.
    pub(crate) fn impulses(&self, k: usize) -> Option<(f64, [f64; 2])> {
        let [n, t1, t2] = &self.points.get(k)?.rows;
        Some((n.lambda, [t1.lambda, t2.lambda]))
    }
}
