//! A body's record in a world: what it is, and where the solver keeps its motion.

use std::sync::Arc;

use kn_geom::{Parts, Shape, SharedShape, Skin};

use crate::{Film, Material, Pose};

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
/// A save keeps everything but the collider, which is rebuilt from the shape (or the parts, or the skin) on load exactly as
/// `kn-physics` builds it when the body is added (`kn_geom::collider`), so a restored body collides as before.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
#[serde(from = "BodyRecord", into = "BodyRecord")]
pub struct BodyEntry {
    /// Its shape, centred on its centre of mass; for a body of several parts, the box that holds them all.
    pub shape: Shape,
    /// What it is made of.
    pub material: Material,
    /// The collision geometry made from its shape, or from its skin where it has one.
    pub collider: SharedShape,
    /// Its dented face, where it is a box struck in ([`BodyEntry::set_skin`]): it collides as this, and still weighs
    /// as its shape.
    pub skin: Option<Arc<Skin>>,
    /// The shapes it collides as at their own places, where it is made of several ([`BodyEntry::set_parts`]).
    pub parts: Option<Arc<Parts>>,
    /// What lies on its surface.
    pub film: Film,
    /// The fastest an overlap with it is pushed out, m/s; `None` for as fast as any other body's.
    pub push_out: Option<f64>,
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
    skin: Option<Skin>,
    parts: Option<Parts>,
    film: Film,
    push_out: Option<f64>,
    place: Place,
    rider: Option<Rides>,
}

impl From<BodyRecord> for BodyEntry {
    fn from(r: BodyRecord) -> Self {
        let mut entry = Self {
            collider: kn_geom::collider(&r.shape),
            shape: r.shape,
            material: r.material,
            skin: None,
            parts: None,
            film: r.film,
            push_out: r.push_out,
            place: r.place,
            rider: r.rider,
        };
        if let Some(parts) = r.parts {
            entry.set_parts(parts);
        }
        entry.set_skin(r.skin);
        entry
    }
}

impl From<BodyEntry> for BodyRecord {
    fn from(e: BodyEntry) -> Self {
        Self {
            shape: e.shape,
            material: e.material,
            skin: e.skin.map(Arc::unwrap_or_clone),
            parts: e.parts.map(Arc::unwrap_or_clone),
            film: e.film,
            push_out: e.push_out,
            place: e.place,
            rider: e.rider,
        }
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
    /// Dents it in: from now it collides as `skin`, or as its shape again with none. `false`, and nothing changes, where
    /// it is no box or the skin leaves it.
    pub fn set_skin(&mut self, skin: Option<Skin>) -> bool {
        if self.parts.is_some() {
            return skin.is_none();
        }
        let Some(skin) = skin else {
            self.collider = kn_geom::collider(&self.shape);
            self.skin = None;
            return true;
        };
        let Some(collider) = skin.fits(&self.shape).then(|| skin.collider()).flatten() else { return false };
        self.collider = collider;
        self.skin = Some(Arc::new(skin));
        true
    }

    /// Makes it several shapes: from now it collides as `parts`, and its shape is the box round them.
    pub fn set_parts(&mut self, parts: Parts) {
        (self.collider, self.shape) = (parts.collider(), parts.around());
        (self.skin, self.parts) = (None, Some(Arc::new(parts)));
    }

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
