//! Bulldozing: the soil a contact pushes ahead of it or against its rut walls (`terrain.md` §3.4).

mod hegedus;

#[cfg(test)]
mod tests;

pub use hegedus::{bulldozing, passive_coefficients};
