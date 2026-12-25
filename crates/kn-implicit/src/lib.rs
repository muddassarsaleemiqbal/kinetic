//! The P3 spike of the physics architecture plan: an implicit machine step in maximal coordinates that factors one
//! sparse system a tick, built beside the reduced-coordinate core and switched on only by the bench that asks for it.
//!
//! Every body keeps its own six velocities. Every joint, rope span, ratio coupling and joint drive is a group of rows
//! in one Karush-Kuhn-Tucker system `[M Gᵀ; G −Σ]`, solved once a tick for the new velocities and the impulses
//! together:
//!
//! - **Integrator:** SPOOK, the linearly implicit stepper of Lacoursière ("Ghosts and machines: regularized
//!   variational methods for interactive simulations of multibodies with dry frictional contacts", PhD thesis, Umeå
//!   University, 2007, ch. 9): a row with compliance `ε` and damping time `τ` gets `Σ = 4ε / (h² (1 + 4d))` and the
//!   right side `−(4/h) Υ g + Υ G v`, with `d = τ/h` and `Υ = 1/(1 + 4d)`. A rigid joint is a row with a tiny,
//!   stated compliance, which also keeps a redundant loop solvable; a spring-damper is the same row with its own
//!   `ε` and `τ`; a pure damper (a hydraulic drive's fall of force with rate) is `Σ = 1/(h c)`.
//! - **Rotation:** positions move on the group, `q ← exp(h ω / 2) q`, and the gyroscopic term is taken half way
//!   through the step (`step/spin.rs`), which neither damps nor feeds a wheel's or a top's turn.
//! - **Factorisation:** a block `LDLᵀ` over the graph of bodies and row groups (Baraff, "Linear-time dynamics using
//!   Lagrange multipliers", SIGGRAPH 1996), in a minimum-degree order found once (`kkt`). The matrix is
//!   quasi-definite (`M ≻ 0`, `Σ ≻ 0`), so any symmetric order factors without pivoting (Vanderbei, "Symmetric
//!   quasidefinite matrices", *SIAM J. Optim.* 5(1), 1995).
//! - **Contacts:** each contact point on a static surface is a three-row group joined to one body alone, so it is
//!   folded into that body's diagonal block before the factorisation and adds no fill. A sticking contact holds an
//!   anchor (no creep but its compliance); a contact that pulls is released and one past its friction cone slides,
//!   each followed by one more factorisation. Joint limits and slack rope spans are handled the same way.
//!
//! - **Loose bodies:** a body no joint or rope holds is outside the system: its contacts, and those between moving bodies,
//!   are solved by sweeps after it, their impulses fed back (`pair`); one at rest sleeps, or is merged into the machine it
//!   rides on (`cargo`).
//!
//! What it leaves out, stated so no result is read past it: member stresses and breaking; static surfaces other than
//! boxes' upward faces, a tilted box being taken as level at its highest corner; and contacts between cargo merged onto
//! one machine and the parts of another.

mod body;
mod cargo;
mod external;
mod hold;
mod kkt;
mod layout;
mod model;
mod motion;
mod pair;
mod rope;
mod rows;
mod save;
mod settle;
mod shafts;
mod solver;
mod state;
mod step;
mod touches;

pub use external::{External, Given, Grip, Law, Side};
pub use model::{BodyDesc, CouplingDesc, JointDesc, Kind, Model, RopeDesc, RopeNode, RopePlace, Settings, Spool};
pub use shafts::{Shaft, ShaftRow, Shafts};
pub use solver::{ReactionIndex, ReactionLoad, Solver, Stats};
pub use state::BodyState;
pub use touches::Touch;

#[cfg(test)]
mod tests;
