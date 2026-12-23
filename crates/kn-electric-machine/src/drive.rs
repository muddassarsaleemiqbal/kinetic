//! A drive's parts outside its motor: the `V/f` law and the DC link with its feed, chopper and trip, its current limit, and its devices on their
//! heat sink.

pub mod dc_link;
pub mod heatsink;
pub mod limit;
pub mod vf;
