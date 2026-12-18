//! Tyres generated from their size designations (`tyres.md` §6): ETRTO and ISO 4000-1 metric passenger and light-truck
//! sizes, ISO 4209 truck sizes, ETRTO/TRA agricultural, off-the-road and aircraft sizes, with the ISO load-index and
//! speed-symbol tables. Truck and car tyres differ only by their data.

mod generate;
mod index;
mod parse;
mod relax;
#[cfg(test)]
mod tests;

pub use generate::{Class, Generated};
pub use index::{load_index, speed_symbol};
pub use parse::{Designation, Prefix};
