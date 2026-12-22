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

use kn_body::Place;
use kn_contact::ContactPoint;
use kn_math::DVec3;
use rayon::prelude::*;

use super::World;

/// Contact pairs a thread takes at a time.
const PAIR_CHUNK: usize = 256;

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
    pub(super) fn impact_turn(&self) -> f64 {
        let step = self.settings.step.value();
        // On the thread pool, in chunks: one after another, scene H's 10,000 settling boxes took 12 % longer a step.
        self.contacts
            .pairs()
            .par_iter()
            .with_min_len(PAIR_CHUNK)
            .map(|pair| {
                let points = self.contacts.points_of(pair).iter();
                points.map(|p| self.point_impact(pair.a, pair.b, p, step)).fold(0.0, kn_math::det::max)
            })
            .reduce(|| 0.0, kn_math::det::max)
    }

    /// The turn an impact at contact point `p` between bodies `a` and `b` adds to the side it turns more, if the
    /// point closes within `step`, else 0.
    fn point_impact(&self, a: usize, b: usize, p: &ContactPoint, step: f64) -> f64 {
        let (pa, pb) = (self.pose_of(a).transform_point(p.local_a), self.pose_of(b).transform_point(p.local_b));
        let n = p.normal;
        let v = self.velocity_at(b, pb) - self.velocity_at(a, pa);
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

    /// The mass `body` shows to a blow along `along` (unit) at the world point `at`: `1 / (1/m + (r × n) · I⁻¹ (r × n))`
    /// (Meriam and Kraige, *Dynamics*, section 6/8), with all that is welded to it and without what only its joints
    /// would bring. `None` for a fixed or removed body: no blow moves it.
    #[must_use]
    pub fn struck_mass(&self, body: super::BodyId, at: DVec3, along: DVec3) -> Option<kn_units::Kilograms> {
        let bi = self.at(body);
        let Place::Link { tree, link } = self.bodies.get(bi)?.place else { return None };
        let side = self.side_on(bi, self.trees.get(tree)?, link, at)?;
        Some(kn_units::Kilograms::new(1.0 / side.inv_mass_along(along)))
    }

    /// Body `body`'s side of a contact at world point `at`, if it is a moving link of an awake tree.
    fn side(&self, body: usize, at: DVec3) -> Option<Side> {
        let Place::Link { tree, link } = self.bodies.get(body)?.place else { return None };
        let t = self.trees.get(tree).filter(|t| !t.asleep)?;
        self.side_on(body, t, link, at)
    }

    /// Body `body`'s side, on link `link` of `t`, awake or not.
    fn side_on(&self, body: usize, t: &kn_articulation::Tree, link: usize, at: DVec3) -> Option<Side> {
        let l = t.links.get(link).filter(|l| l.mass > 0.0)?;
        let inv = |i: f64| if i > 0.0 { 1.0 / i } else { 0.0 };
        let rot = kn_math::DMat3::from_quat(l.pose.rotation);
        let local = kn_math::DMat3::from_diagonal(DVec3::new(inv(l.inertia.x), inv(l.inertia.y), inv(l.inertia.z)));
        Some(Side {
            r: at - self.pose_of(body).position,
            inv_mass: 1.0 / l.mass,
            inv_inertia: rot * local * rot.transpose(),
        })
    }
}
