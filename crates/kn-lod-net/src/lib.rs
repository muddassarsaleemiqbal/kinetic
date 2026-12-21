//! Network level of detail (`docs/design/lod-networks.md`; plan 1.39). This first part is its exact core: Kron
//! reduction of a network's linear interior ([`KronBlock`], §3), which changes no answer and applies at every tier.
//! A whole network's step cadence at a coarser tier ([`Cadence`], §5) is the second. The attach and detach of a Kron
//! block in `kn-net-core`, a component's own cadence and the far circuits' Ward equivalents follow.
//!
//! Part of the `lod` group (rank 16): it depends on `kn-sparse` alone, works over any of its scalars (real for DC,
//! fluids and heat, complex for AC phasors), and no Bevy.

mod cadence;
mod kron;

pub use cadence::Cadence;
pub use kron::{KronBlock, MOST_DEGREE};

#[cfg(test)]
mod tests;
