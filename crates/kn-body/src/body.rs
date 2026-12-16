//! A body's record in a world: what it is, and where the solver keeps its motion.

use kn_geom::{Shape, SharedShape};

use crate::{Material, Pose};

/// Where a body lives.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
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
///
/// A save keeps everything but the collider, which is rebuilt from the shape on load exactly as
/// `kn-physics` builds it when the body is added (`kn_geom::collider`), so a restored body collides as before.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
#[serde(from = "BodyRecord", into = "BodyRecord")]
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

/// A body as a save keeps it: a [`BodyEntry`] without its collider.
#[derive(serde::Serialize, serde::Deserialize)]
struct BodyRecord {
    shape: Shape,
    material: Material,
    place: Place,
    rider: Option<Rides>,
}

impl From<BodyRecord> for BodyEntry {
    fn from(r: BodyRecord) -> Self {
        Self {
            collider: kn_geom::collider(&r.shape),
            shape: r.shape,
            material: r.material,
            place: r.place,
            rider: r.rider,
        }
    }
}

impl From<BodyEntry> for BodyRecord {
    fn from(e: BodyEntry) -> Self {
        Self { shape: e.shape, material: e.material, place: e.place, rider: e.rider }
    }
}

/// Where a body welded into a composite link sits in it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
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
