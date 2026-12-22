//! Heat and wear (`tyres.md` §4): the three-node thermal network of tread surface, carcass and gas, the compound's grip
//! window, and Schallamach–Turner abrasive wear.

mod network;
#[cfg(test)]
mod tests;
mod wear;
mod window;

pub use network::{AIR_HEAT, Heat, Surroundings, Temperatures, ThermalNetwork};
pub use wear::{ABRADABILITY, LEGAL_DEPTH, Tread};
pub use window::GripWindow;
