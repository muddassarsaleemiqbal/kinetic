//! The four levels of detail and the distance bands between them (`person-body-balance.md` §5's table).

mod tier;

pub use tier::{Lod, LodPolicy};

#[cfg(test)]
mod tests;
