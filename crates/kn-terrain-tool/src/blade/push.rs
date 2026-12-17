//! The forces on a blade: the cut at its edge, the pile sliding over the ground ahead, and the soil sliding up the
//! mouldboard.
//!
//! ```text
//! F_push = m g tan φ_loose + c_loose A_base          (Coulomb's law of sliding friction on the pile's base)
//! H = H_edge + F_push
//! V = V_edge − tan δ · F_push                         (Coulomb friction of the soil rising up the mouldboard)
//! ```
//!
//! The edge's cut is Reece's equation ([`crate::cut`]) with the loose cells over its failure wedge as surcharge;
//! the pile itself stays terrain cells, so its mass and base come from the cells pushed this step. The pile's push
//! is taken as normal to the mouldboard, and the soil climbing the face drags the blade up by `tan δ` of it
//! (Coulomb, *Théorie des machines simples*, 1785; any statics text, e.g. Meriam and Kraige, *Engineering
//! Mechanics: Statics*, ch. 6).

use kn_units::{Kilograms, MetersPerSecondSquared, Newtons, Pascals, Radians, SquareMeters};

use crate::cutting::{Tool, cut};

/// The loose soil the blade pushes this step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pile {
    /// Its mass.
    pub mass: Kilograms,
    /// The area of its base on the ground.
    pub base: SquareMeters,
    /// The loose soil's friction angle.
    pub friction: Radians,
    /// The loose soil's cohesion.
    pub cohesion: Pascals,
}

/// The soil's forces on a blade.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BladeForce {
    /// The draft, against the direction of travel.
    pub draft: Newtons,
    /// The vertical force: positive down into the soil, negative lifting the blade.
    pub vertical: Newtons,
    /// The pile's push on the mouldboard.
    pub push: Newtons,
}

/// The forces on a blade cutting with `edge` (its surcharge from the loose cells ahead) and pushing `pile` under
/// `gravity`; the edge's `tool_friction` is the mouldboard's too. `None` where the edge's cut is not defined.
#[must_use]
pub fn blade(edge: &Tool, pile: &Pile, gravity: MetersPerSecondSquared) -> Option<BladeForce> {
    let edge_cut = cut(edge)?;
    let push = (pile.mass.value() * gravity.value() * libm::tan(pile.friction.value())
        + pile.cohesion.value() * pile.base.value())
    .max(0.0);
    let lift = libm::tan(edge.tool_friction.value()) * push;
    Some(BladeForce {
        draft: Newtons::new(edge_cut.draft.value() + push),
        vertical: Newtons::new(edge_cut.vertical.value() - lift),
        push: Newtons::new(push),
    })
}
