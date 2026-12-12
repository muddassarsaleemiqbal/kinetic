//! A body's record in a world: what it is, and where the solver keeps its motion.

use kn_geom::{Shape, SharedShape};

use crate::{Material, Pose};

/// Where a body lives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Place {
    /// A static body, by its index among the world's statics.
    Static(usize),
    /// A link of a tree.
    Link {
        /// The tree's index.
        tree: usize,
        /// The link's index in its tree.
        link: usize,
    },
    /// Removed from the world.
    Removed,
}

/// A body: its shape, material and collider, and where it lives.
#[derive(Clone)]
pub struct BodyEntry {
    /// Its shape, centred on its centre of mass.
    pub shape: Shape,
    /// What it is made of.
    pub material: Material,
    /// The collision geometry made from its shape.
    pub collider: SharedShape,
    /// Where it lives.
    pub place: Place,
    /// Welded into its link with others (a composite link, `kn-articulation`'s `Rider`): its index among the link's
    /// riders and its pose in the link's frame. `None` for a body that is its link.
    pub rider: Option<Rides>,
}

/// Where a body welded into a composite link sits in it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rides {
    /// Its index among the link's riders.
    pub index: usize,
    /// Its pose in the link's frame.
    pub offset: Pose,
}

impl BodyEntry {
    /// The body's pose, given its link's: the link's own for a body that is its link.
    #[must_use]
    #[inline]
    pub fn pose_in(&self, link: Pose) -> Pose {
        match self.rider {
            Some(r) => link.compose(&r.offset),
            None => link,
        }
    }
}
