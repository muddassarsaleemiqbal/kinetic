//! Kinetic's one network solver (plan, section 5.2): every flow domain is a library of elements on one sparse
//! nodal solver.
//!
//! - **Formulation:** nodal analysis in the companion form of the modified nodal approach (Ho, Ruehli & Brennan,
//!   1975). Every element reports its terminal flows and their Jacobian ([`Element`]); conservation at the nodes
//!   (Kirchhoff's current law, the continuity of mass, the balance of heat) is the solver's, shared by all.
//!   Every source has its own internal impedance, as real ones do, so no extra branch unknowns are needed.
//! - **Sparse and reused:** a minimum-degree order and the symbolic factorisation are found once per topology;
//!   only the numbers are refactorised each Newton iteration (`sparse`).
//! - **Nonlinear:** Newton's method with a backtracking line search and a convergence [`Report`].
//! - **Two number kinds, one solver:** `Network<f64>` for DC, hydraulics, fuel, coolant and heat;
//!   `Network<Complex>` for three-phase AC phasors ([`kn_math::Complex`]).
//! - **Coupled to the multibody solver without magic:** motors, pumps, generators and cylinders have mechanical
//!   ports whose effort and its fall with rate drive real joints (`network::ports`).
//! - **Deterministic:** no hash-map iteration, `libm` for transcendental functions, no wall clock.
//!
//! Domains: [`dc`] (battery, resistor, switch, cable, lamp, fuse, DC motor), [`ac`] (generator, line, transformer,
//! loads, fault, breaker), [`fluid`] (pump, tank, hose, orifice, relief, check and directional valves, cylinder,
//! volume) and [`heat`] (heat capacity, conductance, radiator, burner, coolant transport, thermostat), with
//! [`protection`]'s time-current laws shared by fuses and breakers.

pub mod ac;
pub mod dc;
mod element;
pub mod fluid;
pub mod heat;
mod network;
pub mod protection;
mod scalar;
mod sparse;
mod stamp;

pub use element::{Ctx, Domain, Element, Handle, Node, PortDrive, PortKind, PortMotion};
pub use network::{Network, Report, Settings};
pub use scalar::Scalar;
pub use sparse::SolveError;

#[cfg(test)]
mod tests;
