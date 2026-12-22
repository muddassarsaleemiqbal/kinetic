//! The coupling between the network solver and the multibody world (plan, section 19.2: the one place the two
//! solver layers meet; `docs/decisions.md`, entry 4): a network's mechanical port ([`Port`]) on a joint, the drive
//! lines it gives the joint ([`Line`]) and their application to the world ([`apply`]), and the ports a network couples
//! through its nodes, solved with the world's step ([`Groups`]).
//!
//! It depends only on `kn-physics`, `kn-net-core`, `kn-math` and `kn-units`. No Bevy.

mod group;
mod port;
mod search;

pub use group::Groups;
pub use port::{Joints, Line, Port, add, apply};
pub use search::Search;
