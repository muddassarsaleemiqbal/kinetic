//! How fast a body may turn once the impacts its contacts meet this step have struck (#43, decisions §181).
//!
//! A step's substeps are set at its start from how fast each body turns then ([`World::substeps_needed`]), so that
//! the contact rows, read at each substep's start, see little change through it. A body that strikes something
//! within the step starts the step turning slowly and leaves the impact turning fast: a 2.5 g capsule 7 mm across,
//! landing at 18.5 m/s at 60 Hz × 4, left its first substep's impact turning at 150 rad/s across its axis, 0.64 rad
//! in each later substep of that step, and those substeps' friction rows threw it up with twice the energy it had.
//! Here each contact point that closes within the step is struck as a perfectly inelastic impact would strike it,
//! and the turn that impact would add counts as the body's own. Only the added turn: a wheel spinning on its own
//! axis is left out of the split by what it turns already ([`World::substeps_needed`]), and its rolling contact,
//! closing by a hair, adds next to nothing.

use kn_articulation::Tree;
use kn_body::{Place, Pose};
use kn_contact::ContactPoint;
use kn_math::DVec3;
use rayon::prelude::*;

use super::World;
use super::step::Whose;

/// Contact pairs a thread takes at a time.
const PAIR_CHUNK: usize = 256;

/// A body's tree and its link in it, if it is one's.
type Held<'t> = Option<(&'t Tree, usize)>;

/// One side of a contact point: its lever from its body's centre of mass, and the body's mass and inverse inertia
/// about its centre in the world. A static or sleeping side has none.
struct Side {
    r: DVec3,
    inv_mass: f64,
    inv_inertia: kn_math::DMat3,
}

impl Side {
    /// The inverse effective mass the side adds along `dir` at its lever (Mirtich, "Impulse-based Dynamic
    /// Simulation of Rigid Body Systems", PhD thesis, UC Berkeley, 1996, section 4.2: `K = m⁻¹ + (r × d)·I⁻¹(r × d)`).
    fn inv_mass_along(&self, dir: DVec3) -> f64 {
        let rd = self.r.cross(dir);
        self.inv_mass + rd.dot(self.inv_inertia * rd)
    }

    /// The rate of turn impulse `j` at its lever adds to the side.
    fn turn_from(&self, j: DVec3) -> f64 {
        (self.inv_inertia * self.r.cross(j)).length()
    }
}

impl World {
    /// The fastest turn the impacts a body can meet this step would add to it: over each contact point whose sides
    /// close on each other fast enough to touch within the step, the turn a perfectly inelastic impact at that point
    /// adds to each side, with friction up to the pair's coefficient and no more than stops the point's slip.
    /// Each side is taken as a free body: a link held by others is turned less, so this is the most it could be.
    /// A turn of `limit` (rad/s) or less may come back as none: it splits no step. A pair too slow for more is passed over
    /// by what its bodies' speeds could at most give ([`World::could_turn`]); of a pile's settling pairs, that is all.
    ///
    /// Only pairs with a body of `whose` count.
    pub(super) fn impact_turn(&self, limit: f64, whose: Whose<'_>) -> f64 {
        let step = self.settings.step.value();
        // On the thread pool, in chunks: one after another, scene H's 10,000 settling boxes took 12 % longer a step.
        self.contacts
            .pairs()
            .par_iter()
            .with_min_len(PAIR_CHUNK)
            .map(|pair| {
                let points = self.contacts.points_of(pair);
                let of = |body: usize| match self.bodies.get(body).map(|b| b.place) {
                    Some(Place::Link { tree, .. }) => self.is_whose(whose, tree),
                    _ => false,
                };
                if points.is_empty() || !(of(pair.a) || of(pair.b)) {
                    return 0.0;
                }
                let poses = [self.pose_of(pair.a), self.pose_of(pair.b)];
                let links = [self.link_of(pair.a), self.link_of(pair.b)];
                if self.could_turn([pair.a, pair.b], (&poses, &links)) <= limit {
                    return 0.0;
                }
                let hit = |p: &ContactPoint| self.point_impact([pair.a, pair.b], (&poses, &links), p, step);
                points.iter().map(hit).fold(0.0, kn_math::det::max)
            })
            .reduce(|| 0.0, kn_math::det::max)
    }

    /// The most any impact between two bodies could turn either of them, rad/s: `2 V √(m / I)`, for `V` the sum of the
    /// fastest speeds of a point of each and `I` the body's least moment of inertia.
    ///
    /// An impact's impulse `J` is what stops the point along the normal and at most what stops its slip, `v_n / k_n` and `v_t
    /// / k_t`, `k` the pair's inverse effective mass along each. The turning energy it gives a body is part of `½ J · K J`,
    /// whose root is at most the two parts' roots' sum, `(v_n / √k_n + v_t / √k_t) / √2`, and each `k` is at least that body's
    /// own `1 / m`: so `½ I ω² ≤ ½ m (2 V)²`.
    fn could_turn(&self, bodies: [usize; 2], (poses, links): (&[Pose; 2], &[Held<'_>; 2])) -> f64 {
        let (mut speed, mut light) = (0.0, 0.0);
        for ((body, pose), held) in bodies.into_iter().zip(poses).zip(links) {
            let Some(l) = held.and_then(|(t, l)| t.links.get(l)) else { continue };
            let reach = self.bodies.get(body).map_or(f64::INFINITY, |b| b.shape.local_half_extents().length());
            speed += l.v.lin.length() + l.v.ang.length() * ((pose.position - l.dyn_.at).length() + reach);
            let least = kn_math::det::min(l.inertia.x, kn_math::det::min(l.inertia.y, l.inertia.z));
            light = kn_math::det::max(light, if least > 0.0 { l.mass / least } else { f64::INFINITY });
        }
        // A tenth more, for a contact found a hair outside its body's box and for rounding.
        if speed > 0.0 { 2.2 * speed * light.sqrt() } else { 0.0 }
    }

    /// The turn an impact at contact point `p` between bodies `a` and `b` adds to the side it turns more, if the
    /// point closes within `step`, else 0.
    ///
    /// The bodies' poses and links are its caller's, looked up once a pair: most points are not closing, and in a pile of
    /// 10,000 boxes the looking up was most of the pass.
    fn point_impact(
        &self,
        [a, b]: [usize; 2],
        ([pose_a, pose_b], [link_a, link_b]): (&[Pose; 2], &[Held<'_>; 2]),
        p: &ContactPoint,
        step: f64,
    ) -> f64 {
        let (pa, pb) = (pose_a.transform_point(p.local_a), pose_b.transform_point(p.local_b));
        let n = p.normal;
        let speed = |l: &Held<'_>, at: DVec3| l.map_or(DVec3::ZERO, |(t, l)| t.point_velocity(l, at));
        let v = speed(link_b, pb) - speed(link_a, pa);
        let closing = -v.dot(n);
        if closing <= 0.0 || (pb - pa).dot(n) - closing * step > 0.0 {
            return 0.0;
        }
        let sides = [self.side(a, pa), self.side(b, pb)];
        let k = |dir: DVec3| sides.iter().flatten().map(|s| s.inv_mass_along(dir)).sum::<f64>();
        let k_n = k(n);
        if k_n <= 0.0 {
            return 0.0;
        }
        let lambda_n = closing / k_n;
        let slip = v + n * closing;
        let speed = slip.length();
        let friction = if speed > 0.0 {
            let t = slip / speed;
            let k_t = k(t);
            let lambda_t = if k_t > 0.0 { kn_math::det::min(p.friction * lambda_n, speed / k_t) } else { 0.0 };
            t * lambda_t
        } else {
            DVec3::ZERO
        };
        // The impulse on b: out along the normal, against its slip; a takes the opposite.
        let on_b = n * lambda_n - friction;
        let [sa, sb] = sides;
        let turn_a = sa.map_or(0.0, |s| s.turn_from(-on_b));
        let turn_b = sb.map_or(0.0, |s| s.turn_from(on_b));
        kn_math::det::max(turn_a, turn_b)
    }

    /// Body `body`'s tree and its link in it, if it is one's.
    fn link_of(&self, body: usize) -> Held<'_> {
        let Place::Link { tree, link } = self.bodies.get(body)?.place else { return None };
        Some((self.trees.get(tree)?, link))
    }

    /// The mass `body` shows to a blow along `along` (unit) at the world point `at`: `1 / (1/m + (r × n) · I⁻¹ (r × n))`
    /// (Meriam and Kraige, *Dynamics*, section 6/8), with all that is welded to it and without what only its joints
    /// would bring. `None` for a fixed or removed body: no blow moves it.
    #[must_use]
    pub fn struck_mass(&self, body: super::BodyId, at: DVec3, along: DVec3) -> Option<kn_units::Kilograms> {
        let bi = self.at(body);
        let Place::Link { tree, link } = self.bodies.get(bi)?.place else { return None };
        let side = self.side_on(self.trees.get(tree)?, link, at)?;
        Some(kn_units::Kilograms::new(1.0 / side.inv_mass_along(along)))
    }

    /// Body `body`'s side of a contact at world point `at`, if it is a moving link of an awake tree.
    fn side(&self, body: usize, at: DVec3) -> Option<Side> {
        let Place::Link { tree, link } = self.bodies.get(body)?.place else { return None };
        let t = self.trees.get(tree).filter(|t| !t.asleep)?;
        self.side_on(t, link, at)
    }

    /// Body `body`'s side, on link `link` of `t`, awake or not.
    fn side_on(&self, t: &kn_articulation::Tree, link: usize, at: DVec3) -> Option<Side> {
        let l = t.links.get(link).filter(|l| l.mass > 0.0)?;
        let inv = |i: f64| if i > 0.0 { 1.0 / i } else { 0.0 };
        let rot = kn_math::DMat3::from_quat(l.pose.rotation);
        let local = kn_math::DMat3::from_diagonal(DVec3::new(inv(l.inertia.x), inv(l.inertia.y), inv(l.inertia.z)));
        Some(Side { r: at - l.pose.position, inv_mass: 1.0 / l.mass, inv_inertia: rot * local * rot.transpose() })
    }
}

#[cfg(test)]
mod tests;
