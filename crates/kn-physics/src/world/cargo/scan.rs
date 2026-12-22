//! The look for bodies to merge: each loose body's support, how long it has sat still on it, and the welds made.

use kn_articulation::{JointDesc, JointKind};
use kn_body::{Place, Pose};
use kn_contact::ContactPoint;
use kn_math::{DQuat, DVec3};

use super::settings::{Cargo, CargoState, Weld};
use crate::World;

/// The most a support's normal may lean from straight up: its cosine, 30°.
const UPRIGHT: f64 = 0.866;
/// The least share of a body's weight its support must carry.
const CARRIED: f64 = 0.25;
/// The narrowest patch, m from its centre to its nearest edge, a merge is made on: a body balanced on an edge or a
/// point is left alone.
const NARROWEST: f64 = 0.01;

/// A body's support found in a look: the pair, whether the body is its second side, and the push it carried.
#[derive(Clone, Copy)]
struct Found {
    pair: usize,
    b_side: bool,
    push: f64,
}

/// A merge to make: what the body rests on, the body, the weld's frame in the world (its x axis the contact normal,
/// into the body), the contact's friction and the patch's half-width.
struct Plan {
    support: usize,
    body: usize,
    frame: Pose,
    mu: f64,
    reach: f64,
}

impl World {
    /// Adds `span` to the time every loose body has sat still on its support, restarts it for every other, and
    /// merges each that has sat still `settle` long.
    pub(super) fn merge_settled(&mut self, state: &mut CargoState, span: f64) {
        let found = self.cargo_supports();
        state.still.resize(self.bodies.len(), 0.0);
        let settle = state.settings.settle.value();
        let mut plans = Vec::new();
        for (b, (f, still)) in found.iter().zip(state.still.iter_mut()).enumerate() {
            let Some(f) = f.filter(|f| self.sits_still(b, *f, &state.settings)) else {
                *still = 0.0;
                continue;
            };
            *still += span;
            if *still >= settle
                && let Some(plan) = self.plan(b, f)
            {
                plans.push(plan);
            }
        }
        for plan in plans {
            if let Some(still) = state.still.get_mut(plan.body) {
                *still = 0.0;
            }
            let (pp, pc) = (self.pose_of(plan.support), self.pose_of(plan.body));
            let mut desc = JointDesc::new(JointKind::Fixed, DVec3::ZERO, DVec3::ZERO, DVec3::X);
            desc.anchor_parent = pp.inverse().transform_point(plan.frame.position);
            desc.frame_parent = pp.rotation.inverse() * plan.frame.rotation;
            desc.anchor_child = pc.inverse().transform_point(plan.frame.position);
            desc.frame_child = pc.rotation.inverse() * plan.frame.rotation;
            if let Ok(joint) = self.join(plan.support, plan.body, &desc) {
                let (body, support, mu, reach, made) = (plan.body, plan.support, plan.mu, plan.reach, self.steps);
                state.welds.push(Weld { joint, body, support, mu, reach, made, share: 0.0, rock: 0.0 });
                state.merges += 1;
            }
        }
    }

    /// Each body's support: the contact pair with the most push among those where it is a loose body on a machine's
    /// body and every point's normal stands within 30° of straight up.
    fn cargo_supports(&self) -> Vec<Option<Found>> {
        let mut found: Vec<Option<Found>> = vec![None; self.bodies.len()];
        let up = (-self.settings.gravity).normalize_or_zero();
        if up == DVec3::ZERO {
            return found;
        }
        for (pair, entry) in self.contacts.pairs().iter().enumerate() {
            for b_side in [false, true] {
                let (body, other) = if b_side { (entry.b, entry.a) } else { (entry.a, entry.b) };
                if !self.loose(body) || !self.machine(other) {
                    continue;
                }
                let points = self.contacts.points_of(entry);
                let sign = if b_side { 1.0 } else { -1.0 };
                if points.is_empty() || points.iter().any(|p| (p.normal * sign).dot(up) < UPRIGHT) {
                    continue;
                }
                let push: f64 = points.iter().map(|p| p.lambda_n).sum();
                if let Some(slot) = found.get_mut(body)
                    && slot.is_none_or(|s| push > s.push)
                {
                    *slot = Some(Found { pair, b_side, push });
                }
            }
        }
        found
    }

    /// Whether `body` is a loose body, awake: a free tree of one link of its own.
    fn loose(&self, body: usize) -> bool {
        let Some(Place::Link { tree, link: 0 }) = self.bodies.get(body).map(|e| e.place) else { return false };
        self.trees.get(tree).is_some_and(|t| {
            t.links.len() == 1 && t.is_free() && !t.asleep && t.links.first().is_some_and(|l| l.riders.is_empty())
        })
    }

    /// Whether `body` belongs to a machine: a tree of more than one link.
    fn machine(&self, body: usize) -> bool {
        let Some(Place::Link { tree, .. }) = self.bodies.get(body).map(|e| e.place) else { return false };
        self.trees.get(tree).is_some_and(|t| t.links.len() > 1)
    }

    /// Whether `body` sits still on its support `f`: the support carries at least a quarter of its weight, and it
    /// moves and turns with the support within `slide` and `spin`, and its turn moves its farthest point within `slide`
    /// (the relative motion Coevoet et al. merge on; a
    /// point's sticking flag was asked too, and on a sprung bed it flickers off at almost every look).
    fn sits_still(&self, body: usize, f: Found, cargo: &Cargo) -> bool {
        let Some(entry) = self.contacts.pairs().get(f.pair) else { return false };
        let points = self.contacts.points_of(entry);
        let h = self.impulse_step;
        let weight = self.link_mass(body).unwrap_or(0.0) * self.settings.gravity.length();
        if points.is_empty() || h <= 0.0 || f.push / h < CARRIED * weight {
            return false;
        }
        let other = if f.b_side { entry.a } else { entry.b };
        let centre = self.pose_of(body).position;
        let (v, w) = self.velocity_of(body);
        let Some(Place::Link { tree, link }) = self.bodies.get(other).map(|e| e.place) else { return false };
        let Some(t) = self.trees.get(tree) else { return false };
        let wo = t.links.get(link).map_or(DVec3::ZERO, |l| l.v.ang);
        // Its farthest point turns with the support within `slide` too: a big load rocking slowly is not still.
        let reach = self.bodies.get(body).map_or(0.0, |e| e.shape.local_half_extents().length());
        let turn = (w - wo).length();
        (v - t.point_velocity(link, centre)).length() <= cargo.slide.value()
            && turn <= cargo.spin.value()
            && turn * reach <= cargo.slide.value()
            && friction_share(points) <= cargo.margin
    }

    /// The weld `body` would be merged by onto its support `f`: at the middle of the patch, its x axis the mean
    /// normal into the body; `None` for a patch narrower than [`NARROWEST`], or one its weight does not stand over.
    fn plan(&self, body: usize, f: Found) -> Option<Plan> {
        let entry = self.contacts.pairs().get(f.pair)?;
        let points = self.contacts.points_of(entry);
        let (sign, pose) = (if f.b_side { 1.0 } else { -1.0 }, self.pose_of(body));
        let local = |p: &ContactPoint| if f.b_side { p.local_b } else { p.local_a };
        let at: Vec<DVec3> = points.iter().map(|p| pose.transform_point(local(p))).collect();
        let n = points.iter().map(|p| p.normal * sign).sum::<DVec3>().normalize_or_zero();
        let count = f64::from(u32::try_from(at.len()).ok()?);
        if n == DVec3::ZERO || count == 0.0 {
            return None;
        }
        let centre = at.iter().copied().sum::<DVec3>() / count;
        let [t1, t2] = kn_contact::tangents(n);
        let flat: Vec<[f64; 2]> = at.iter().map(|&p| [(p - centre).dot(t1), (p - centre).dot(t2)]).collect();
        let reach = patch_reach(&flat);
        if reach < NARROWEST {
            return None;
        }
        // What it weighs must stand over the patch, or something else holds it up too: a load across a truck's two forks was
        // welded to one of them, which its weight then tipped off, cut a few steps later, and jolted, once a second.
        let over = pose.position - centre;
        if kn_math::det::hypot(over.dot(t1), over.dot(t2)) > reach {
            return None;
        }
        let mu = points.iter().map(|p| p.friction).sum::<f64>() / count;
        let other = if f.b_side { entry.a } else { entry.b };
        let frame = Pose::new(centre, DQuat::from_rotation_arc(DVec3::X, n));
        Some(Plan { support: other, body, frame, mu, reach })
    }
}

/// The share of what a contact's friction can hold (`μ` times its push) that its points' friction carries: their
/// friction impulses summed as a vector over `μ` times their normal impulses, as the welds' check reads its shear
/// (`check.rs`). A body whose contact carries more than `margin` of it is not sitting still but about to slide: a box
/// on a bed pushed ever harder, its weld cut at 80 % and the box still on its bed in full detail, merged again as it
/// began to slip at 5 mm/s and was cut again a few steps later.
fn friction_share(points: &[ContactPoint]) -> f64 {
    let (mut shear, mut hold) = (DVec3::ZERO, 0.0);
    for p in points {
        let [t1, t2] = kn_contact::tangents(p.normal);
        let [l1, l2] = p.lambda_t;
        shear += t1 * l1 + t2 * l2;
        hold += p.friction * p.lambda_n;
    }
    if hold > 0.0 { shear.length() / hold } else { 0.0 }
}

/// The distance from the origin (the points' mean, inside their hull) to the nearest edge of the convex hull of
/// `points` in the contact plane; zero for fewer than three points or a hull of no area. The hull by Andrew's
/// monotone chain (Andrew, "Another efficient algorithm for convex hulls in two dimensions", *Information Processing
/// Letters* 9(5), 1979).
fn patch_reach(points: &[[f64; 2]]) -> f64 {
    let mut sorted = points.to_vec();
    sorted.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    let mut hull: Vec<[f64; 2]> = Vec::new();
    for pass in 0..2 {
        let start = hull.len();
        let ordered: Vec<[f64; 2]> = if pass == 0 { sorted.clone() } else { sorted.iter().rev().copied().collect() };
        for p in ordered {
            while hull.len() >= start + 2 {
                let (Some(&a), Some(&b)) = (hull.get(hull.len() - 2), hull.last()) else { break };
                if cross(a, b, p) > 0.0 {
                    break;
                }
                hull.pop();
            }
            hull.push(p);
        }
        hull.pop();
    }
    if hull.len() < 3 {
        return 0.0;
    }
    let mut nearest = f64::INFINITY;
    for (i, &p) in hull.iter().enumerate() {
        let Some(&q) = hull.get((i + 1) % hull.len()) else { continue };
        let len = kn_math::det::hypot(q[0] - p[0], q[1] - p[1]);
        if len <= 0.0 {
            return 0.0;
        }
        nearest = nearest.min(cross(p, q, [0.0, 0.0]).abs() / len);
    }
    nearest
}
