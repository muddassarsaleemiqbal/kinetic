//! The welds inside a composite over a step the machine solver took: each composite is one body there, so what its welds
//! carry is read from how its parts moved and what bore on them, as the world's own steps read it
//! (`kn-articulation`, `Tree::weld_forces`).

use kn_articulation::{ExternalSide, JointPlace};
use kn_body::{Pose, Sv};

use super::World;

impl World {
    /// Reads every weld's load over a step of `h`, the trees' velocities and the joints' and rows' loads found. Each link's
    /// `dyn_.a` holds the velocity it began the step with.
    pub(super) fn read_welds(&mut self, h: f64) {
        let mut meshed = vec![0.0; self.joints.len()];
        for c in &self.couplings {
            for &(j, ratio) in &c.terms {
                if let Some(m) = meshed.get_mut(j) {
                    *m += ratio * c.load;
                }
            }
        }
        for t in self.trees.iter_mut().filter(|t| !t.asleep && t.links.iter().any(|l| !l.riders.is_empty())) {
            for i in 0..t.links.len() {
                let frame = t.joint_frame(i);
                let Some(l) = t.links.get_mut(i) else { continue };
                let (v, was) = (l.v, l.dyn_.a);
                // The spatial acceleration: a point's own less what turning carries it round by.
                l.dyn_.a = Sv::new((v.ang - was.ang) / h, (v.lin - was.lin) / h - v.ang.cross(v.lin));
                l.dyn_.vb = v;
                for r in &mut l.riders {
                    r.impulse = Sv::ZERO;
                }
                if let (Some(frame), Some((ji, desc))) = (frame, l.joint)
                    && let Some(j) = self.joints.get(ji)
                {
                    let (mut force, mut moment) = (j.load.force, j.load.moment);
                    let mesh = meshed.get(ji).copied().unwrap_or(0.0);
                    match desc.kind {
                        kn_articulation::JointKind::Slider { .. } => force.x += mesh,
                        _ => moment.x += mesh,
                    }
                    l.dyn_.dv = about(l.dyn_.at, frame, frame.rotation * force, frame.rotation * moment);
                }
            }
        }
        self.bear_on_riders(h);
        let loads: Vec<_> = self
            .trees
            .iter()
            .filter(|t| !t.asleep && t.links.iter().any(|l| !l.riders.is_empty()))
            .flat_map(|t| self.tree_weld_loads(t, h))
            .collect();
        for (j, load) in loads {
            if let Some(e) = self.joints.get_mut(j) {
                e.load = load;
            }
        }
    }

    /// Adds what the loops' joints, the external rows and the contacts put on welded parts to those parts' impulses over a step of `h`.
    fn bear_on_riders(&mut self, h: f64) {
        let mut bears = Vec::new();
        for j in self.joints.iter().filter(|j| j.place == JointPlace::Loop) {
            let child = self.pose_of(j.child).compose(&Pose::new(j.desc.anchor_child, j.desc.frame_child));
            let (force, moment) = (child.rotation * j.load.force * h, child.rotation * j.load.moment * h);
            bears.push((j.child, child.position, force, moment));
            bears.push((j.parent, child.position, -force, -moment));
        }
        for e in self.externals.iter().filter(|e| e.lambda != 0.0) {
            for side in e.sides.iter().flatten() {
                if let ExternalSide::Body { body, force, local, moment } = *side {
                    bears.push((body, self.pose_of(body).transform_point(local), force * e.lambda, moment * e.lambda));
                }
            }
        }
        for pair in self.contacts.pairs() {
            let qb = self.pose_of(pair.b);
            for p in self.contacts.points_of(pair) {
                let (ra, rb) = p.arms(self.pose_of(pair.a).rotation, qb.rotation);
                let (xa, xb) = (self.pose_of(pair.a).position + ra, qb.position + rb);
                let [t, s] = kn_contact::tangents(p.normal);
                let force = p.normal * p.lambda_n + t * p.lambda_t[0] + s * p.lambda_t[1];
                // Each where the point is on it: since the step began the one has slid along the other, 5 cm at 12 m/s.
                bears.push((pair.a, xa, -force, kn_math::DVec3::ZERO));
                bears.push((pair.b, xb, force, kn_math::DVec3::ZERO));
            }
        }
        for (body, at, force, moment) in bears {
            let Some(b) = self.bodies.get(body) else { continue };
            let (Some(rider), kn_body::Place::Link { tree, link }) = (b.rider, b.place) else { continue };
            let Some(l) = self.trees.get_mut(tree).and_then(|t| t.links.get_mut(link)) else { continue };
            let from = l.dyn_.at;
            if let Some(r) = l.riders.get_mut(rider.index) {
                r.impulse += Sv::new(moment + (at - from).cross(force), force);
            }
        }
    }
}

/// A force and a moment at `frame` as a spatial force about `at`.
fn about(at: kn_math::DVec3, frame: Pose, force: kn_math::DVec3, moment: kn_math::DVec3) -> Sv {
    Sv::new(moment + (frame.position - at).cross(force), force)
}
