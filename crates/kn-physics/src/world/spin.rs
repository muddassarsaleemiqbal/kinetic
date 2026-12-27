//! Which bodies' turn is read within a step, and how fast a tree turns that something reads: what splits a step (`World::substeps_needed`).

use kn_body::Place;
use kn_math::DVec3;

use super::World;

impl World {
    /// Each body, whether a contact, a loop joint or a rope reads its angle within the step. A contact on a round side
    /// whose centre of curvature is on the body's own hinge axis does not: a wheel's tyre on the ground meets it where
    /// the normal through its axle meets its rim, whatever its angle (`kn-constraint`, `View::separation`), so a
    /// spinning wheel need not split the step (spike W, `wheelspin-RESULTS.md`). Any other contact point (a flat face,
    /// an edge, a lug) does.
    pub(super) fn read_bodies(&self) -> Vec<bool> {
        let mut read = vec![false; self.bodies.len()];
        let mut mark = |b: usize| {
            if let Some(slot) = read.get_mut(b) {
                *slot = true;
            }
        };
        for pair in self.contacts.pairs() {
            for p in self.contacts.points_of(pair) {
                if !self.round_on_axis(pair.a, p.round[0], p.centre_a) {
                    mark(pair.a);
                }
                if !self.round_on_axis(pair.b, p.round[1], p.centre_b) {
                    mark(pair.b);
                }
            }
        }
        for j in self.loops() {
            mark(j.parent);
            mark(j.child);
        }
        for r in &self.ropes {
            for n in &r.nodes {
                mark(n.body);
            }
        }
        // An external row reads its body's turn unless its point is on the axis the body spins about: then the row,
        // its force and moment in world axes, is the same at any angle the body turns to (a tyre's rows written in its
        // hub's frame, `tyres-tracks-rail.md` §4.2, K5). Through a point on the rim, it turns with the body.
        // A step under way knows whether any row is on a body: a drivetrain's are all on its shafts' joints.
        let roster = &self.lone.roster;
        let externals = if roster.called && roster.on_bodies.is_empty() { &[] } else { self.externals.as_slice() };
        for e in externals {
            for side in e.sides.iter().flatten() {
                if let kn_articulation::ExternalSide::Body { body, local, .. } = *side
                    && !self.on_axis(body, local)
                {
                    mark(body);
                }
            }
        }
        read
    }

    /// Whether a contact point on `body`, of radius of curvature `round` about `centre` (the body's coordinates), is
    /// round about the axis of the hinge the body turns on: its centre on that axis, to rounding. For a lone free
    /// body, on its axis of symmetry (`Link::on_symmetry_axis`; #81).
    fn round_on_axis(&self, body: usize, round: f64, centre: DVec3) -> bool {
        round > 0.0 && self.on_axis(body, centre)
    }

    /// Whether a point on `body` (the body's coordinates) is on the axis of the hinge it turns on, to rounding, or for
    /// a lone free body on its axis of symmetry: a point the body's spin does not move.
    fn on_axis(&self, body: usize, centre: DVec3) -> bool {
        let Some(b) = self.bodies.get(body) else { return false };
        let Place::Link { tree, link } = b.place else { return false };
        // A rider's centre in its composite link's frame, where the link's joint is given.
        let centre = b.rider.map_or(centre, |r| r.offset.transform_point(centre));
        let Some(t) = self.trees.get(tree) else { return false };
        if let [lone] = t.links.as_slice()
            && lone.parent == kn_articulation::Parent::Free
        {
            return lone.on_symmetry_axis(centre);
        }
        let Some((_, d)) = t.links.get(link).and_then(|l| l.joint) else {
            return false;
        };
        if !matches!(d.kind, kn_articulation::JointKind::Hinge { .. }) {
            return false;
        }
        let axis = d.frame_child * DVec3::X;
        let r = centre - d.anchor_child;
        (r - axis * r.dot(axis)).length() <= 1e-9 * kn_math::det::max(r.length(), 1.0)
    }
}

/// The fastest a tree's joints and root turn, leaving out each leaf that spins on its own axis
/// (`kn-articulation`, `Link::spins_on_its_axis`) and that nothing touches: no contact, loop joint or rope reads
/// where it has turned to, so no row is linearised about a turn it makes (a pump's rotor, a drive shaft). A rotor
/// hinged straight to the world is such a leaf, its tree's only link (#81). A lone free body that nothing reads
/// turns, for this, only as fast as its axis of symmetry does (`Link::free_turn`): a spinning wheel thrown clear.
pub(super) fn turning(t: &kn_articulation::Tree, read: &[bool]) -> f64 {
    // A composite link is read if any of its riders is (round 13 review, risk 12: a contact on a rider other than the
    // first went unseen, and a spinning hub's welded cube met a block in one long step).
    let unread = |l: &kn_articulation::Link| {
        let body_unread = |b: usize| !read.get(b).copied().unwrap_or(true);
        if l.riders.is_empty() { body_unread(l.body) } else { l.riders.iter().all(|r| body_unread(r.body)) }
    };
    if let [lone] = t.links.as_slice()
        && lone.parent == kn_articulation::Parent::Free
    {
        return if unread(lone) { lone.free_turn(t.root_w).0 } else { t.root_w.length() };
    }
    t.links
        .iter()
        .zip(t.leaves())
        .map(|(l, leaf)| if leaf && unread(l) && l.spins_on_its_axis() { 0.0 } else { l.qd.length() })
        .chain([t.root_w.length()])
        .fold(0.0, kn_math::det::max)
}
