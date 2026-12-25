//! The world's model as the implicit solver's (`kn-implicit`): its bodies, joints, couplings and ropes as they stand,
//! each world joint's index in the model and whether it turns, and the joints' motion read back as ports read it.

use kn_couple::Joints;
use kn_implicit::{BodyDesc, CouplingDesc, JointDesc, Kind, Model, RopeDesc, RopeNode, RopePlace, Solver, Spool};
use kn_net::PortRates;
use kn_physics::{Export, JointId, JointKind, JointMotion};
use kn_units::{Meters, MetersPerSecond, Radians, RadiansPerSecond};

/// Each world joint's model joint and whether it turns, by world joint index.
pub type Map = Vec<Option<(usize, bool)>>;

/// The model of `export`, and its joint map.
pub fn model(export: &Export) -> (Model, Map) {
    let bodies = export
        .bodies
        .iter()
        .map(|b| BodyDesc {
            mass: if b.fixed { 0.0 } else { b.mass.max(1e-3) },
            inertia: b.inertia.max(kn_math::DVec3::splat(1e-6)),
            position: b.pose.position,
            rotation: b.pose.rotation,
            velocity: kn_math::DVec3::ZERO,
            angular_velocity: kn_math::DVec3::ZERO,
            shape: b.shape,
            friction: b.friction,
            group: b.group,
            fixed: b.fixed,
            collides: true,
        })
        .collect();
    let widest = export.joints.iter().map(|(id, _)| id.index() + 1).max().unwrap_or(0);
    let mut map: Map = vec![None; widest];
    let mut joints = Vec::new();
    for (id, j) in &export.joints {
        let d = &j.desc;
        let c = &d.compliance;
        // The spike has no play: a loose pin or ball is the tight one.
        let made = match d.kind {
            JointKind::Pin { .. } => JointKind::Hinge { limits: None },
            JointKind::Socket { .. } => JointKind::Ball,
            k => k,
        };
        let (kind, limits, stiffness, damping, friction, rotary) = match made {
            JointKind::Fixed => (Kind::Fixed, None, 0.0, 0.0, 0.0, false),
            JointKind::Hinge { limits } => (
                Kind::Hinge,
                limits.map(|[a, b]| [a.value(), b.value()]),
                c.angular_stiffness.value(),
                c.angular_damping.value(),
                d.friction.torque.value(),
                true,
            ),
            JointKind::Slider { limits } => (
                Kind::Slider,
                limits.map(|[a, b]| [a.value(), b.value()]),
                c.linear_stiffness.value(),
                c.linear_damping.value(),
                d.friction.force.value(),
                false,
            ),
            JointKind::Ball => (Kind::Ball, None, c.angular_stiffness.value(), c.angular_damping.value(), 0.0, true),
            // The spike has no six-axis spring row: a bushing's bodies go apart there (no stress scene has one).
            JointKind::Bushing(_) | JointKind::Pin { .. } | JointKind::Socket { .. } => continue,
        };
        if let Some(slot) = map.get_mut(id.index()) {
            *slot = Some((joints.len(), rotary));
        }
        joints.push(JointDesc {
            parent: j.parent,
            child: j.child,
            kind,
            anchor_parent: d.anchor_parent,
            frame_parent: d.frame_parent,
            anchor_child: d.anchor_child,
            frame_child: d.frame_child,
            stiffness,
            damping,
            friction,
            limits,
            start: j.position.unwrap_or(f64::NAN),
        });
    }
    let couplings = export
        .couplings
        .iter()
        .map(|(terms, rest)| CouplingDesc {
            terms: terms.iter().filter_map(|&(j, r)| map.get(j).copied().flatten().map(|(k, _)| (k, r))).collect(),
            rest: *rest,
        })
        .collect();
    let ropes = export.ropes.iter().map(rope).collect();
    (Model { bodies, joints, ropes, couplings }, map)
}

/// A rope as the solver takes it.
fn rope(r: &kn_physics::RopeExport) -> RopeDesc {
    RopeDesc {
        spool: r.spool.map(|s| Spool { root: s.root, width: s.width, diameter: s.diameter, length: s.length }),
        nodes: r
            .nodes
            .iter()
            .enumerate()
            .map(|(ni, &(body, place))| RopeNode {
                body,
                place: match place {
                    kn_physics::RopePlace::Point(p) => RopePlace::Point(p),
                    // `World::export` leaves a rope's mass nodes out; were one there, it is a point at its centre.
                    kn_physics::RopePlace::Mass => RopePlace::Point(kn_math::DVec3::ZERO),
                    kn_physics::RopePlace::Rim { centre, axis, radius, sense } => RopePlace::Rim {
                        centre,
                        axis,
                        radius,
                        slip_friction: r.slip_friction.get(ni).copied().flatten(),
                        sense,
                    },
                },
                // A rim the rope has left in the world is off its path here too, and both take it back alike.
                off: !r.on.get(ni).copied().unwrap_or(true),
            })
            .collect(),
        free: r.free.clone(),
        ends: r.ends.clone(),
        stiffness: r.stiffness,
        retardation: r.retardation,
        mass: r.density,
    }
}

/// The solver's joints as the ports read them.
pub struct View<'a> {
    /// The solver.
    pub solver: &'a Solver,
    /// The joint map.
    pub map: &'a Map,
}

impl Joints for View<'_> {
    fn motion(&self, joint: JointId) -> Option<JointMotion> {
        let (k, rotary) = self.map.get(joint.index()).copied().flatten()?;
        let (q, qd) = self.solver.joint_motion(k);
        Some(if rotary {
            JointMotion::Turning { angle: Radians::new(q), rate: RadiansPerSecond::new(qd) }
        } else {
            JointMotion::Sliding { travel: Meters::new(q), rate: MetersPerSecond::new(qd) }
        })
    }

    fn rates(&self, _: JointId) -> PortRates {
        PortRates::Between(1)
    }
}

#[cfg(test)]
mod tests;
