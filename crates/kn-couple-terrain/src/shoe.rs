//! A track's shoe or a rigid wheel on soil that gives way under it: the terrain-coupled contact (`terrain.md` §5,
//! §6.2 item 2), rigid-plastic on Bekker's virgin curve, leaving its rut in the ground. The rigid wheel is the lab's
//! Bekker test wheel (plan 1.10) until the brush tyre of 1d.

#[cfg(test)]
mod edge;
#[cfg(test)]
mod hill;
mod lie;
mod press;
#[cfg(test)]
mod rolling;
mod soil;
#[cfg(test)]
mod tests;

pub use press::{Shoe, TrackDetail};
