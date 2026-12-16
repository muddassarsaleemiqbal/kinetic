//! What the constraint solvers read and change of a world, borrowed from it for a pass: its settings, bodies,
//! statics, trees, joints, couplings and contacts, and the solvers' own kept state.

use kn_articulation::{CouplingEntry, ExternalEntry, JointEntry, Tree};
use kn_body::{BodyEntry, Place, Pose};
use kn_contact::ContactSet;

use crate::Settings;
use crate::lone::Lone;

/// A world as the constraint solvers see it: the world (`kn-physics`) lends its parts for each pass.
pub struct Scene<'a> {
    /// How the world is stepped.
    pub settings: Settings,
    /// Substeps in the current step: the settings' count, or more while something turns fast.
    pub substeps_now: usize,
    /// What the contacts' natural frequency is scaled by in the current substeps: 1, or the count a step is split by
    /// for a body pressed far above its weight (decisions §125).
    pub contact_scale: f64,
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
    /// The external rows (`kn_articulation::ExternalEntry`).
    pub externals: &'a mut Vec<ExternalEntry>,
    /// The step's contact points.
    pub contacts: &'a mut ContactSet,
    /// The ropes, their bodies by index.
    pub ropes: &'a mut Vec<kn_rope::Rope<usize>>,
    /// The packed solver for lone bodies.
    pub lone: &'a mut Lone,
    /// Trees whose motion could not be integrated, counted.
    pub faults: &'a mut u64,
    /// Contact constraints the packed solver's passes left unsettled at their last sweep, counted.
    pub unsettled: &'a mut u64,
}

/// A body's current pose (static or link), from a world's bodies, statics and trees.
#[must_use]
pub fn pose_of(bodies: &[BodyEntry], statics: &[Pose], trees: &[Tree], body: usize) -> Pose {
    match bodies.get(body).map(|b| b.place) {
        Some(Place::Static(s)) => statics.get(s).copied().unwrap_or_default(),
        Some(Place::Link { tree, link }) => trees
            .get(tree)
            .and_then(|t| t.links.get(link))
            .zip(bodies.get(body))
            .map_or(Pose::IDENTITY, |(l, b)| b.pose_in(l.pose)),
        _ => Pose::IDENTITY,
    }
}
