//! Lead-acid cells: the kinetic battery model's two charge wells under the cell's two-RC circuit, made from a
//! battery's label (its 20-hour capacity, Peukert exponent and cold-cranking current), with its capacity in the cold,
//! its electrolyte's freezing, and what overcharge, standing flat and frost do to it (`abuse`).

mod abuse;
mod freeze;
mod kibam;
mod rating;
#[cfg(test)]
mod tests;

pub use abuse::Condition;
pub(crate) use abuse::{THERMONEUTRAL, acceptance, given};
pub use freeze::{THAW_MARGIN, freezing_point, ice, specific_gravity};
pub use kibam::{Kibam, OVER_DISCHARGE, Wells};
pub use rating::{cell, cell_heat, cranking_cell};
