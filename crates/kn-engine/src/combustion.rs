//! Combustion: the event-resolved per-cylinder cycle (`machines-engines.md` §1 and §3.2; `prevalidate-machines.md`
//! §2.1). At each cylinder's IVC its closed cycle is trapped; at its fuel decision (start of injection or spark) the
//! fuel is read and the cycle integrated on to EVO; the gas-exchange strokes then close the cycle's work table that
//! drives the crank-angle kernel.

mod closed;
mod exchange;
mod ignition;
mod table;
#[cfg(test)]
mod tests;

pub use closed::{Burn, Closed, SPRAY, Surroundings, Vent};
pub use exchange::exchange;
pub use ignition::{Wiebe, diesel_delay, end_gas_delay};
pub use table::{COMPRESSION, EVO, EXCHANGE, POINTS, TDC, Table, Timing};
