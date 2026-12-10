//! A body's record in a world: what it is, and where the solver keeps its motion.

use kn_geom::{Shape, SharedShape};

use crate::Material;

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
}
