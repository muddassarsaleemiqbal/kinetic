//! A track's road wheel or a tyre on soil that gives way under it: the terrain-coupled contact (`terrain.md` §5,
//! §6.2 item 2), rigid-plastic on Bekker's virgin curve, leaving its rut in the ground.

mod press;
#[cfg(test)]
mod tests;

pub use press::Shoe;
