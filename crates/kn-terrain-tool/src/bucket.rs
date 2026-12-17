//! A bucket's rated capacity (`terrain.md` §4.2 A).

mod capacity;

pub use capacity::{heap_volume, heaped_volume};

#[cfg(test)]
mod tests;
