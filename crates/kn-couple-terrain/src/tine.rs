//! A ripper's shank or a plough's body: a narrow lip deep in the bank that breaks the ground it passes through and
//! lays it back loose, where it was or turned over to one side (`terrain.md` §4.2 C and D); or, in its place, a power harrow's rotors, which stir it.

mod board;
mod heap;
mod slot;
mod stir;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod worn;

pub use slot::{Throw, Tine};
