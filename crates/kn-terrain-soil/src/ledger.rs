//! The exact soil mass ledger (`terrain.md` §1, §2.4): soil is counted in whole ticks of 625 µg per kind, so cutting,
//! carrying, dumping and relaxing move whole ticks and the total never changes by rounding.

mod count;

#[cfg(test)]
mod tests;

pub use count::{Ledger, TICK, ticks_in};
