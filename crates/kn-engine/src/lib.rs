//! Piston combustion engines (`docs/design/machines-engines.md`; plan 1.18): a parametric engine from a 0.05 L
//! single to a 65 L V16, from its geometry, fuel and the parts of its air path; and gas turbines with a free power turbine ([`turboshaft`]),
//! from what their makers print of them.
//!
//! The crate is the engine's physics alone (`machines` group, rank 12): no world, no bodies, no networks. Coupling
//! its crank torque to a hinge, its heat to the coolant and oil networks and its intake to the atmosphere is
//! `kn-couple-machines`'s (plan 1.19); the seams it needs are the plain inputs and outputs here.
//!
//! Every model cites its published source in its module's doc comment; nothing is taken from any game.

pub mod air;
pub mod combustion;
pub mod crank;
pub mod engine;
pub mod exhaust;
pub mod friction;
pub mod gas;
pub mod governor;
pub mod spec;
pub mod turboshaft;
