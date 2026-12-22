//! A read-only copy of the world's model for another solver to be built from (the implicit machine step's spike,
//! `kn-implicit`, set beside this one by `kn-stress`): every body's mass, inertia, pose and shape, every joint's
//! description and position, every coupling and every rope's nodes and spans, as they stand now. Nothing here changes
//! the world.

use kn_body::{Place, Pose};
use kn_geom::Shape;
use kn_math::DVec3;

use super::{BodyId, JointId, World};
use crate::JointDesc;

/// A body as it stands.
#[derive(Clone, Copy, Debug)]
pub struct BodyExport {
    /// Its mass, kg (0 for a static body).
    pub mass: f64,
    /// Its principal central inertia along its own axes, kg m².
    pub inertia: DVec3,
    /// Its pose (its centre of mass and axes).
    pub pose: Pose,
    /// Its shape.
    pub shape: Shape,
    /// Its material's friction.
    pub friction: f64,
    /// Its collision group (0 for none; bodies in the same non-zero group do not collide).
    pub group: u32,
    /// Whether it is static.
    pub fixed: bool,
}

/// A joint as it stands.
#[derive(Clone, Copy, Debug)]
pub struct JointExport {
    /// Its parent body's index.
    pub parent: usize,
    /// Its child body's index.
    pub child: usize,
    /// How it was described.
    pub desc: JointDesc,
    /// Its free coordinate (a tree hinge's angle or slider's travel), if the world tracks one.
    pub position: Option<f64>,
}

/// A rope as it stands: its nodes (body index and where on it), each span's free length and ends, `E A` and its
/// retardation time.
#[derive(Clone, Debug)]
pub struct RopeExport {
    /// Its nodes as it was made (start, rims, end), the rims it has left among them.
    pub nodes: Vec<(usize, kn_rope::Place)>,
    /// Whether it lies on each node: false for a rim it has left (`kn-rope`, `leave.rs`), which is not on its path.
    pub on: Vec<bool>,
    /// Sliding capstan friction `μ` per node (`None` when the rope turns with the rim or is pinned).
    pub slip_friction: Vec<Option<f64>>,
    /// The rope wound on its drum, when it starts on one: its layers set the radius it leaves at.
    pub spool: Option<kn_rope::Spool>,
    /// Each span's free length, m: a span between each two nodes it lies on.
    pub free: Vec<f64>,
    /// Each span's ends, world.
    pub ends: Vec<(DVec3, DVec3)>,
    /// `E A`, N.
    pub stiffness: f64,
    /// Its mass a metre, kg/m.
    pub density: f64,
    /// The Kelvin-Voigt retardation time, s.
    pub retardation: f64,
}

/// The world's model as it stands.
#[derive(Clone, Debug, Default)]
pub struct Export {
    /// Every body, by index (a removed one as static and massless).
    pub bodies: Vec<BodyExport>,
    /// Every unbroken joint, with its id.
    pub joints: Vec<(JointId, JointExport)>,
    /// Every coupling: (joint index, ratio) terms and the value held.
    pub couplings: Vec<(Vec<(usize, f64)>, f64)>,
    /// Every rope.
    pub ropes: Vec<RopeExport>,
}

impl BodyId {
    /// Its index among the world's bodies.
    #[must_use]
    pub const fn index(self) -> usize {
        self.0
    }
}

impl JointId {
    /// Its index among the world's joints.
    #[must_use]
    pub const fn index(self) -> usize {
        self.0
    }
}

impl World {
    /// A copy of the world's model as it stands now.
    #[must_use]
    pub fn export(&self) -> Export {
        let bodies = (0..self.bodies.len()).map(|i| self.body_export(i)).collect();
        let joints = self
            .joints()
            .filter_map(|id| {
                let j = self.joints.get(id.0)?;
                let position = self.joint_motion(id).map(|m| match m {
                    crate::JointMotion::Turning { angle, .. } => angle.value(),
                    crate::JointMotion::Sliding { travel, .. } => travel.value(),
                });
                Some((id, JointExport { parent: j.parent, child: j.child, desc: j.desc, position }))
            })
            .collect();
        // A compliant coupling is set each step by what it couples (`compliant.rs`); another solver takes none.
        let couplings =
            self.couplings.iter().filter(|c| c.compliant.is_none()).map(|c| (c.terms.clone(), c.rest)).collect();
        let ropes = self
            .ropes
            .iter()
            .map(|r| RopeExport {
                // Every rim, those the rope has left marked off its path (`kn-rope`, `leave.rs`), and the spans that
                // hold rope: another solver follows the rims leaving and taking the rope back.
                // A span hanging on mass nodes (`rope_nodes.rs`) is exported as the one span it was made as, its parts'
                // free lengths added and its ends its first part's start and its last part's end: the machine solver
                // has no mass nodes, and the nodes' bodies are exported as a removed body is.
                nodes: r.nodes.iter().filter(|n| n.place != kn_rope::Place::Mass).map(|n| (n.body, n.place)).collect(),
                on: r.nodes.iter().filter(|n| n.place != kn_rope::Place::Mass).map(kn_rope::Node::is_on).collect(),
                slip_friction: r
                    .nodes
                    .iter()
                    .filter(|n| n.place != kn_rope::Place::Mass)
                    .map(|n| match n.grip {
                        kn_rope::Grip::Slides { friction } => Some(friction),
                        kn_rope::Grip::Turns => None,
                    })
                    .collect(),
                spool: r.spool,
                free: spans(r).map(|(free, _)| free).collect(),
                ends: spans(r).map(|(_, ends)| ends).collect(),
                stiffness: r.stiffness,
                density: r.density,
                retardation: r.retardation,
            })
            .collect();
        Export { bodies, joints, couplings, ropes }
    }

    /// Body `i` as it stands: a link's own mass, or its rider's where it is welded into a composite link.
    pub(super) fn body_export(&self, i: usize) -> BodyExport {
        let pose = self.pose_of(i);
        let Some(b) = self.bodies.get(i) else {
            return BodyExport {
                mass: 0.0,
                inertia: DVec3::ZERO,
                pose,
                shape: Shape::Box { half_extents: DVec3::splat(0.01) },
                friction: 0.0,
                group: 0,
                fixed: true,
            };
        };
        let (mass, inertia, fixed) = match b.place {
            Place::Link { tree, link } => {
                let l = self.trees.get(tree).and_then(|t| t.links.get(link));
                let rider = l.and_then(|l| l.riders.iter().find(|r| r.body == i));
                match (rider, l) {
                    (Some(r), _) => (r.mass, r.inertia, false),
                    (None, Some(l)) => (l.mass, l.inertia, false),
                    (None, None) => (0.0, DVec3::ZERO, true),
                }
            }
            Place::Static(_) | Place::Removed => (0.0, DVec3::ZERO, true),
        };
        // A rope's mass node is exported as a removed body is: the machine solver has no mass nodes.
        let (mass, inertia, fixed) =
            if self.rope_nodes.has(i) { (0.0, DVec3::ZERO, true) } else { (mass, inertia, fixed) };
        let group = self.groups.get(i).copied().unwrap_or(0);
        BodyExport { mass, inertia, pose, shape: b.shape, friction: b.material.friction, group, fixed }
    }
}

/// A rope's design spans that hold rope, in order: each one's free length and ends, its parts between its mass nodes
/// joined.
fn spans(r: &kn_rope::Rope<usize>) -> impl Iterator<Item = (f64, (DVec3, DVec3))> + '_ {
    (0..r.design_spans()).filter_map(|j| {
        let parts = r.design_segments(j)?;
        if !r.live(parts.start) {
            return None;
        }
        let live = || parts.clone().filter(|&k| r.live(k)).filter_map(|k| r.segments.get(k));
        let free = live().map(|s| s.free).sum();
        Some((free, (live().next()?.span.a, live().next_back()?.span.b)))
    })
}
