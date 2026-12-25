//! Which kinds of body touch which, by the pair's kinds and never by timing: each body is a member of some layers
//! and touches some layers, and two bodies collide only when each is a member of a layer the other touches. This is
//! the category and mask filter of Box2D (Catto, *Box2D v3 documentation*, "Simulation: filtering"; the same rule as
//! Bullet's collision filter group and mask).
//!
//! A tyred wheel is the case it is for (`tyres-tracks-rail.md` §4.2, step 4): the ground and a deck carry it through
//! its tyre's rows, so its collider must not also touch them, while it still meets everything else through its shape.

use super::{BodyId, World};

/// A body's layers: those it is a member of and those it touches, as bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct ContactLayers {
    /// The layers the body is a member of.
    pub member: u32,
    /// The layers whose members it touches.
    pub touches: u32,
}

impl ContactLayers {
    /// A body's layers until it is given others: a member of the first layer, touching every layer.
    pub const DEFAULT: Self = Self { member: 1, touches: u32::MAX };

    /// The layers of a body that touches nothing, as a shaft inside its gearbox does: no step looks how far a force may carry it.
    pub const NONE: Self = Self { member: 0, touches: 0 };

    /// Whether two bodies with these layers may touch: each is a member of a layer the other touches.
    #[must_use]
    pub fn allow(self, other: Self) -> bool {
        self.member & other.touches != 0 && other.member & self.touches != 0
    }
}

impl Default for ContactLayers {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl World {
    /// Sets a body's contact layers: from now on it touches another body only when each is a member of a layer the
    /// other touches (a tyred wheel touches nothing in the ground's layer, the ground's rows carrying it instead).
    pub fn set_contact_layers(&mut self, body: BodyId, layers: ContactLayers) {
        let bi = self.at(body);
        if bi >= self.bodies.len() {
            return;
        }
        if self.layers.len() <= bi {
            self.layers.resize(bi + 1, ContactLayers::DEFAULT);
        }
        let was = self.layers.get_mut(bi).map_or(layers, |l| core::mem::replace(l, layers));
        if was == layers {
            return;
        }
        self.edits += 1;
        // It may touch what it did not, or no longer what it rested on.
        self.wake_tree_of(bi);
        let all = core::mem::take(&mut self.layers);
        let of = |x: usize| all.get(x).copied().unwrap_or_default();
        self.drop_contacts(|a, b| of(a).allow(of(b)));
        self.layers = all;
    }

    /// A body's contact layers.
    #[must_use]
    pub fn contact_layers(&self, body: BodyId) -> ContactLayers {
        let bi = self.at(body);
        self.layers.get(bi).copied().unwrap_or_default()
    }

    /// Whether body `body` (by index) touches nothing, by its layers.
    pub(super) fn untouched(&self, body: usize) -> bool {
        self.layers.get(body).is_some_and(|l| l.member == 0 || l.touches == 0)
    }

    /// Whether nothing on tree `t` touches anything, by its bodies' layers.
    pub(super) fn all_untouched(&self, t: &kn_articulation::Tree) -> bool {
        !self.layers.is_empty()
            && t.links.iter().all(|l| self.untouched(l.body) && l.riders.iter().all(|r| self.untouched(r.body)))
    }

    /// Whether the bodies `a` and `b` (by index) may touch by their layers.
    pub(crate) fn layers_allow(&self, a: usize, b: usize) -> bool {
        let of = |x: usize| self.layers.get(x).copied().unwrap_or_default();
        of(a).allow(of(b))
    }
}
