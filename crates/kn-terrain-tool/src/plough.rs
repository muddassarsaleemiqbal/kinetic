//! A mouldboard plough body: share, mouldboard and landside (`terrain.md` §4.2 D).

mod body;

#[cfg(test)]
mod tests;

pub use body::{PloughBody, PloughForce, plough};
