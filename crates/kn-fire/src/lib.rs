//! Fire (`damage-wear-impacts.md` §7; plan 1.27), with no Bevy and no physics of its own: the world says what is
//! burning and where, and this says how hard, what it uses up, what puts it out and what it does to steel.
//!
//! - [`ignition`]: when a fuel lights: oxygen, and a hot surface, a spark into its vapour or lightning.
//! - [`pool`]: a burning pool's mass rate and heat release by Babrauskas's law.
//! - [`room`]: the room it burns in, well mixed: the oxygen the fire consumes (Huggett's constant), the burning rate
//!   falling as the oxygen does, and a CO₂ discharge that floods the room and puts the fire out below its limiting
//!   oxygen.
//! - [`steel`]: EN 1993-1-2's softening of structural steel and its heating unprotected in a fire.
//!
//! It depends only on `kn-units` and `kn-math`.

pub mod ignition;
pub mod pool;
pub mod room;
pub mod steel;

pub use ignition::{Source, ignites};
pub use pool::{Fuel, Pool};
pub use room::Room;
pub use steel::{Exposure, Member, modulus_reduction, specific_heat, yield_reduction};
