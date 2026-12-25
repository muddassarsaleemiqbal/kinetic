//! The network solver's core (plan, section 5.2): elements, nodes and one sparse nodal solver shared by every flow
//! domain.
//!
//! - **Formulation:** nodal analysis in the companion form of the modified nodal approach (Ho, Ruehli & Brennan,
//!   1975). Every element reports its terminal flows and their Jacobian ([`Element`]); conservation at the nodes
//!   (Kirchhoff's current law, the continuity of mass, the balance of heat) is the solver's, shared by all.
//!   Every source has its own internal impedance, as real ones do, so no extra branch unknowns are needed.
//! - **Sparse and reused:** a minimum-degree order and the symbolic factorisation are found once per topology;
//!   only the numbers are refactorised each Newton iteration (`kn-sparse`).
//! - **Nonlinear:** Newton's method with a backtracking line search and a convergence [`Report`].
//! - **Two number kinds, one solver:** `Network<f64>` for DC, hydraulics, fuel, coolant and heat;
//!   `Network<Complex>` for three-phase AC phasors ([`kn_math::Complex`]).
//! - **Coupled to the multibody solver without magic:** motors, pumps, generators and cylinders have mechanical
//!   ports whose effort and its fall with rate drive real joints (`network::ports`).
//! - **The Norton handoff:** a device the network cannot stamp itself hands it a per-step multi-port Norton
//!   equivalent ([`NortonEquivalent`], on the network as a [`Norton`] element) and reads its potentials back; its
//!   sensitivity to its own currents is [`Network::response`].
//! - **Deterministic:** no hash-map iteration, `libm` for transcendental functions, no wall clock.
//!
//! Part of the networks layer (plan, section 19.2), below every domain crate (`kn-net-dc`, `kn-net-ac`,
//! `kn-net-fluid`, `kn-net-heat`). It depends only on `kn-sparse`, `kn-math`, `kn-units` and `libm`. No Bevy.

mod element;
mod network;
mod norton;
pub mod stamp;

pub use element::{
    Branch, Ctx, Domain, Element, ElementClone, ElementSave, Handle, Limit, Line, Node, PortDrive, PortKind,
    PortMotion, Store,
};
pub use kn_sparse::{Scalar, SolveError};
pub use network::{Network, PortGroup, PortRates, Report, Settings};
pub use norton::{Norton, NortonEquivalent};
