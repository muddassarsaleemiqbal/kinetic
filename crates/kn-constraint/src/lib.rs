//! The constraint solvers (plan, section 19.2: solvers, physics): each substep's rows (contacts, joint limits, joint
//! friction, loop joints, ratio couplings), solved by soft projected Gauss-Seidel for contacts and exactly, block by
//! block, for joint rows (`docs/decisions.md`, entry 2), with every active row projected back onto its position.
//! Contacts between lone bodies go to a packed solver that colours its constraints and solves them in wide lanes
//! on the thread pool, with results that do not depend on the number of threads (`lone`). A world lends its parts
//! to the solvers as a [`Scene`] for each pass.
//!
//! It depends only on `kn-units`, `kn-math`, `kn-body`, `kn-articulation` and `kn-contact`. No Bevy.

mod block;
mod closed;
mod dense;
mod drift;
mod external;
mod flight;
mod held;
mod home;
mod keep;
mod lone;
mod loose;
mod part;
mod project;
mod ropes;
mod roster;
mod rows;
mod scene;
mod series;
mod settings;
mod solve;
mod springs;
mod substep;
mod turning;
mod view;

pub use block::Block;
pub use dense::solve_symmetric;
pub use held::persisted;
pub use home::{at_home, runs, split, through};
pub use lone::{FastSet, HERTZ, Lone, RATE, STILL};
pub use roster::Roster;
pub use rows::{Owner, Row};
pub use scene::{Scene, pose_of};
pub use settings::Settings;
