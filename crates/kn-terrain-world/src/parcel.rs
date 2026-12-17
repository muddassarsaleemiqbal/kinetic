//! Soil parcels: soil in the air, poured from a bucket or spilled off a lip, carried ballistically with its exact
//! ticks until it lands and joins the loose soil where it falls (`terrain.md` §2.3, §6.5 phase 5).

mod flight;

#[cfg(test)]
mod tests;

pub use flight::{Parcel, ParcelId, advance_parcels};
