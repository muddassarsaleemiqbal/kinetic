//! What a film cannot show, checked from inside a run (`docs/design/look-stability.md` §4). A run started with
//! `--check FILE` adds [`LookCheckPlugin`]; any other run has none of it.
//!
//! - [`mesh`] (CK-3): every mesh handed to the renderer is whole: finite points, indices in range, no triangle without
//!   area, normals of unit length that face with their triangle.
//! - `pose` (CK-4): every drawn mesh stands where its lab put it at the picture's moment, and was put there by the
//!   one way there is ([`kn_shell::Placed`]).
//! - [`plane`] (CK-5): in a held scene no two surfaces of different paint lie in one plane, one over the other.
//! - `life` (CK-7): what is drawn is counted every picture.
//! - `nowhere` (CK-12): every drawn mesh has a place, and every number a panel gives is one.
//! - The culling twin (CK-8) is drawn by `--uncull`, which draws everything whether in view or not.
//!
//! Each finding is a line of JSON in the file ([`Finding`]); `kn-visual-check` reads it. The agent player never can: it is
//! told nothing a person would not see.

mod finding;
mod life;
pub mod mesh;
mod nowhere;
pub mod plane;
mod plugin;
mod pose;
mod search;

pub use finding::Finding;
pub use plugin::{LookCheckPlugin, UncullPlugin};
