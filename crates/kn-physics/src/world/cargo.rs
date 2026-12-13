//! Cargo merging (plan P5): a loose body resting still on a machine is welded to what it rests on, so it rides in
//! the machine's composite link (`composite.rs`) and costs nothing to solve, and the weld is cut again the moment the
//! load it carries would leave what the contact it stands for could hold.
//!
//! This is adaptive merging as Coevoet, Benchekroun and Kry describe it ("Adaptive merging for rigid body
//! simulation", *ACM Transactions on Graphics* 36(4), 2017): bodies whose relative motion stays below a threshold for
//! a while are merged into one rigid body, and split when the contact forces the merged body needs leave the Coulomb
//! cone. Here the merge is a fixed joint, whose load the composite's statics already give (`welded.rs`): its push
//! along the contact normal, its shear against `μ` times that push, its tipping moment against the push times the
//! contact patch's half-width, and its twist against the friction a patch can hold. A merge is exact in where the
//! body stands; what it changes is that the body cannot creep while it holds, and that it leaves the instant the
//! margin is crossed, not as a slide builds. Off by default ([`World::set_cargo`]): the reference it is measured
//! against is today's full-detail solve.

mod check;
mod scan;
mod settings;

pub(crate) use settings::CargoState;
pub use settings::{Cargo, CargoCounts};
