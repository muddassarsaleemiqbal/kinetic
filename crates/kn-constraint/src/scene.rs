//! What the constraint solvers read and change of a world, borrowed from it for a pass: its settings, bodies,
//! statics, trees, joints, couplings and contacts, and the solvers' own kept state.

use kn_articulation::{CouplingEntry, JointEntry, Tree};
use kn_body::{BodyEntry, Place, Pose};
use kn_contact::ContactSet;

use crate::Settings;
use crate::block::Block;
use crate::lone::Lone;
use crate::rows::{Owner, Row};

/// A world as the constraint solvers see it: the world (`kn-physics`) lends its parts for each pass.
pub struct Scene<'a> {
    /// How the world is stepped.
    pub settings: Settings,
    /// Substeps in the current step: the settings' count, or more while something turns fast.
    pub substeps_now: usize,
    /// The bodies.
    pub bodies: &'a [BodyEntry],
    /// Static bodies' poses, by static index.
    pub statics: &'a [Pose],
    /// The trees.
    pub trees: &'a mut Vec<Tree>,
    /// The joints.
    pub joints: &'a mut Vec<JointEntry>,
    /// The ratio couplings.
    pub couplings: &'a mut Vec<CouplingEntry>,
    /// The step's contact points.
    pub contacts: &'a mut ContactSet,
    /// The packed solver for lone bodies.
    pub lone: &'a mut Lone,
    /// The constraint rows' buffer, reused every substep.
    pub row_buffer: &'a mut Vec<Row>,
    /// The joint rows' owners and blocks, kept through a step's substeps.
    pub block_cache: &'a mut (Vec<Owner>, Vec<Block>),
}

/// A body's current pose (static or link), from a world's bodies, statics and trees.
#[must_use]
pub fn pose_of(bodies: &[BodyEntry], statics: &[Pose], trees: &[Tree], body: usize) -> Pose {
    match bodies.get(body).map(|b| b.place) {
        Some(Place::Static(s)) => statics.get(s).copied().unwrap_or_default(),
        Some(Place::Link { tree, link }) => {
            trees.get(tree).and_then(|t| t.links.get(link)).map_or(Pose::IDENTITY, |l| l.pose)
        }
        _ => Pose::IDENTITY,
    }
}
