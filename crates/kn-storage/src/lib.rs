//! Energy storage (`docs/design/machines-storage.md`; plan 1.15): cells, packs, supercapacitors and liquid tanks.
//!
//! The crate is storage physics alone: no network, no bodies and no solver (`machines` group, rank 12, on the
//! foundation only). Each store gives what a network or the multibody world needs from it as plain numbers: a cell
//! string's Thevenin line `(E_eq, R_eq)` for a step, which `kn-net-dc` stamps, and a tank's payload and slosh force,
//! which `World::set_body_payload` and `World::apply_force` take. Coupling them is `kn-couple-machines`'s (plan 1.19).
//!
//! Every model cites its published source in its module's doc comment; nothing is taken from any game. The
//! validation cases (`machines-storage.md` §6.2: DC-06, DC-07, ST-01 to ST-06) are tests beside the models they
//! check.

pub mod cell;
#[cfg(test)]
mod cost;
pub mod lead_acid;
pub mod lithium;
pub mod pack;
pub mod supercap;
pub mod tank;
