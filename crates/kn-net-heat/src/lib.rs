//! Heat: temperature (K) and heat flow (W) on `Network<f64>`, the lumped-capacitance method (Incropera & DeWitt,
//! *Fundamentals of Heat and Mass Transfer*, 6th ed., section 5.1 and ch. 3's thermal circuits).
//!
//! A heat node holds a [`HeatCapacity`]; [`Conductance`]s join nodes; [`Convection`] loses heat to the air
//! (`h A ΔT`, a radiator's `UA ΔT`), and an [`Outside`] surface to the wind and the sky, whose sun it takes in; a [`HeatSource`] puts heat in (a burner's flame); a [`Transport`] carries heat
//! with a flowing coolant from one node to the next (upwind, `ṁ c_p T`); a [`CrossFlowExchanger`] carries it through
//! a radiator's core and gives the air its ε-NTU share. Cables put their I²R into their own heat node (`kn-net-dc`'s
//! `Cable`). The reference node is absolute zero, which no element touches.
//!
//! Part of the networks layer (plan, section 19.2). It depends only on `kn-net-core`, `kn-math` and `kn-units`.
//! No Bevy.

mod elements;
mod exchanger;

pub use elements::{Conductance, Convection, HeatCapacity, HeatSource, Outside, Sky, Transport};
pub use exchanger::{CrossFlowExchanger, effectiveness};

#[cfg(test)]
mod tests;
