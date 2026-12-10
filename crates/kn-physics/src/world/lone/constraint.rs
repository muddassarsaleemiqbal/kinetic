//! The lone bodies' contact constraints: which touching pairs the packed solver takes, its constraints of up to
//! four points, their colours, and each substep's anchors and effective masses.

use kn_math::DVec3;

use super::state::BodyMass;
use super::{Lone, STILL};
use crate::pose::Pose;
use crate::world::{ContactPoint, JointPlace, Place, World};

/// The most points in one constraint; a pair with more gets several (Rapier does the same).
pub(crate) const MAX_POINTS: usize = 4;
/// Colours tried before a constraint goes to the overflow colour, which is solved in order on one thread.
const COLOURS: u32 = 48;

/// One contact point in the packed solver.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Point {
    /// The anchors relative to each body's centre of mass at the substep's start, in world axes.
    pub(crate) ra: DVec3,
    pub(crate) rb: DVec3,
    /// The step's world normal, from a to b.
    pub(crate) n: DVec3,
    /// The normal row's angular terms on each side, `r × n`, and their responses `I⁻¹ (r × n)`: the normal row
    /// is used in every pass, so these are formed once a substep.
    pub(crate) ca: DVec3,
    pub(crate) cb: DVec3,
    pub(crate) ia: DVec3,
    pub(crate) ib: DVec3,
    /// The separation at the substep's start.
    pub(crate) s0: f64,
    pub(crate) mass_n: f64,
    pub(crate) mass_t: [f64; 2],
    pub(crate) lambda_n: f64,
    pub(crate) lambda_t: [f64; 2],
    /// Where the position projection puts this point's separation, if it is pushing.
    pub(crate) target: Option<f64>,
}

/// A packed contact constraint: up to four points between two bodies.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Constraint {
    /// Each side's packed body, or [`STILL`].
    pub(crate) a: u32,
    pub(crate) b: u32,
    /// A still side's pose, fixed for the step.
    pub(crate) still: [Pose; 2],
    /// The first point's index in the contact set, and how many.
    pub(crate) first: usize,
    pub(crate) count: usize,
    pub(crate) friction: f64,
    pub(crate) points: [Point; MAX_POINTS],
}

/// A constraint before its points are filled in: what the colouring needs.
#[derive(Clone, Copy, Debug)]
struct Head {
    a: u32,
    b: u32,
    still: [Pose; 2],
    first: usize,
    count: usize,
    friction: f64,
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
                    let mut k = 0;
                    while k < count {
                        let n = (count - k).min(MAX_POINTS);
                        heads.push(Head { a, b, still: [pa, pb], first: first + k, count: n, friction });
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
        lone.colour(&heads);
        self.lone = lone;
    }
}

impl Lone {
    /// Greedy colouring: each constraint takes the lowest colour neither of its bodies has yet, so no colour has
    /// two constraints on one body and a colour's constraints can be solved at once (Catto, "Solver2D", 2024, and
    /// Box2D v3's graph colouring). Constraints are then grouped by colour, keeping their order within it. It runs
    /// in order on one thread, so the colours never depend on the thread count.
    fn colour(&mut self, heads: &[Head]) {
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
        self.constraints.clear();
        self.constraints.extend(order.iter().filter_map(|&i| heads.get(i)).map(|h| Constraint {
            a: h.a,
            b: h.b,
            still: h.still,
            first: h.first,
            count: h.count,
            friction: h.friction,
            points: [Point::default(); MAX_POINTS],
        }));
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

/// `1 / (Σ m⁻¹ + (r × d) · I⁻¹ (r × d))` over the moving sides, or 0 if nothing moves.
fn effective_mass(d: DVec3, sides: [(Option<&BodyMass>, DVec3); 2]) -> f64 {
    let k: f64 = sides
        .iter()
        .filter_map(|&(m, r)| {
            let m = m?;
            let rd = r.cross(d);
            Some(m.inv_mass + rd.dot(m.inv_inertia * rd))
        })
        .sum();
    if k > 1e-12 { 1.0 / k } else { 0.0 }
}

impl Constraint {
    /// Sets the anchors, separations and effective masses from the bodies' poses at the substep's start, keeping
    /// the impulses.
    pub(crate) fn refresh(&mut self, mass: &[BodyMass], points: &[ContactPoint]) {
        let (pa, ma) = side(self.a, self.still[0], mass);
        let (pb, mb) = side(self.b, self.still[1], mass);
        let found = points.get(self.first..self.first + self.count).unwrap_or(&[]);
        for (q, p) in self.points.iter_mut().zip(found) {
            let (xa, xb) = (pa.transform_point(p.local_a), pb.transform_point(p.local_b));
            let n = p.normal;
            q.n = n;
            q.s0 = (xb - xa).dot(n);
            q.ra = xa - pa.position;
            q.rb = xb - pb.position;
            q.ca = q.ra.cross(n);
            q.cb = q.rb.cross(n);
            q.ia = ma.map_or(DVec3::ZERO, |m| m.inv_inertia * q.ca);
            q.ib = mb.map_or(DVec3::ZERO, |m| m.inv_inertia * q.cb);
            let sides = [(ma, q.ra), (mb, q.rb)];
            q.mass_n = effective_mass(n, sides);
            q.mass_t = tangents(n).map(|t| effective_mass(t, sides));
        }
    }

    /// Takes the impulses kept with the contact points.
    pub(crate) fn load_impulses(&mut self, points: &[ContactPoint]) {
        let found = points.get(self.first..self.first + self.count).unwrap_or(&[]);
        for (q, p) in self.points.iter_mut().zip(found) {
            q.lambda_n = p.lambda_n;
            q.lambda_t = p.lambda_t;
        }
    }

    /// Keeps the impulses with the contact points, for the next step.
    pub(crate) fn store_impulses(&self, points: &mut [ContactPoint]) {
        let found = points.get_mut(self.first..self.first + self.count).unwrap_or(&mut []);
        for (q, p) in self.points.iter().zip(found) {
            p.lambda_n = q.lambda_n;
            p.lambda_t = q.lambda_t;
        }
    }
}
