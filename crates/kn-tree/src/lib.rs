//! Standing trees as structures (`docs/design/world-buildings-vegetation.md` §2.4): what one weighs, how it sways, what bends its
//! stem to breaking and what turns its roots out of the ground.
//!
//! - [`species`]: green wood's strength, stiffness and weight, and a crown's share of the tree, by species.
//! - [`stem`]: the tapered stem: its wood, its bending, where a load breaks it and how much work a blow must do to.
//! - [`roots`]: the moment the roots and their soil hold, by the tree's weight, the soil and how deep they reach, over the angle
//!   they have turned through; it lets go for good past its peak.
//! - [`saw`]: a chain saw's cut through a log: the wood's energy, and how the log's weight closes the kerf on the bar.
//! - [`crown`]: the wind's drag on a crown that folds together as it blows harder.
//!
//! Part of the domain layer (plan, section 19.2). It holds laws and no world: `kn-couple-tree` puts trees into one.

pub mod crown;
pub mod roots;
pub mod saw;
pub mod species;
pub mod stem;

pub use crown::Crown;
pub use roots::{Anchorage, Bed, Roots};
pub use saw::{Bite, Kerf, Saw, Side};
pub use species::Species;
pub use stem::Stem;
