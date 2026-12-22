//! The synchronous generator and its controls (`machines-electric.md` §4): the machine's flux states and rotor angle
//! (`machine`), its exciter and voltage regulator (`excitation`), droop sharing and the island's reference frequency
//! (`sharing`), and the synchroscope with its sync-check relay (`synchroscope`), and the
//! relays that take a set off the bus (`protection`).
//!
//! The machine faces a network as a balanced EMF behind its sub-transient impedance each step, which `kn-net-ac`
//! stamps with its `Source`; the network's solved currents come back to `SyncMachine::commit`. Wiring the two and the
//! shaft together is `kn-couple-machines`'s (plan 1.19); this crate's tests close the loop on a hand-solved bus.

pub mod excitation;
pub mod machine;
pub mod protection;
pub mod sharing;
pub mod synchroscope;

pub use excitation::{Avr, AvrSettings, Supply};
pub use machine::{ShaftDrive, SyncMachine, SyncParams};
pub use protection::{Protection, Trip};
pub use sharing::{Droop, Rotor};
pub use synchroscope::{Reading, Side, SyncCheck};

#[cfg(test)]
mod parallel_tests;
#[cfg(test)]
mod tests;
