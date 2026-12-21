//! A deterministic spatial grid (`person.md` §6: no hash-map iteration; sums in a fixed order whatever the threads).

mod cells;

pub use cells::Grid;

#[cfg(test)]
mod tests;
