//! Fire (`damage-wear-impacts.md` §7; plan 1.27), with no Bevy and no physics of its own: the world says what is
//! burning and where, and this says how hard, what it uses up, what puts it out and what it does to steel.
//!
//! - [`detector`]: heads, eyes and cables that find a fire, what they take for one, and the panel that lets the bottles go.
//! - [`extinguisher`]: a bottle of powder, how long it lasts and how large a fire it puts out.
//! - [`kindling`]: how long a live wire's arc or a hot exhaust takes to light dry grass.
//! - [`crown`]: when a tree's crown takes fire, and the burning flakes it throws ahead.
//! - [`grass`]: fire that runs through grass, brush and litter, how fast, how tall and what stops it.
//! - [`ignition`]: when a fuel lights: oxygen, and a hot surface, a spark into its vapour or lightning.
//! - [`sparks`]: the flecks of hot metal a grinder, a blade on stone or a dragging chain throws, and the fine fuel they light.
//! - [`spill`]: fuel spilt on the ground, fed by a leak, running out thin, burning off and soaking in.
//! - [`solid`]: a tyre, a tank or a plank that the heat falling on it lights, and that burns over a growing face.
//! - [`blast`]: flammable gas gathering in a closed space, and what lighting it does to the walls.
//! - [`burst`]: a receiver or a bottle whose shell parts, its blast and what it throws.
//! - [`dust`]: dust in the air of a closed leg or bin, how hard it goes off, and the panels that let it out.
//! - [`cells`]: a battery's cells that run away: the gas they vent, and how it burns.
//! - [`pool`]: a burning pool's mass rate and heat release by Babrauskas's law.
//! - [`room`]: the room it burns in, well mixed: the oxygen the fire consumes (Huggett's constant), the burning rate
//!   falling as the oxygen does, and a CO₂ discharge that floods the room and puts the fire out below its limiting
//!   oxygen.
//! - [`aluminium`]: how much sooner aluminium softens, and that it stays soft.
//! - [`steel`]: EN 1993-1-2's softening of structural steel and its heating unprotected in a fire.
//!
//! It depends only on `kn-units` and `kn-math`.

pub mod aluminium;
pub mod blast;
pub mod burst;
pub mod cells;
pub mod crown;
pub mod detector;
pub mod dust;
pub mod extinguisher;
pub mod grass;
pub mod ignition;
pub mod kindling;
pub mod pool;
pub mod room;
pub mod solid;
pub mod sparks;
pub mod spill;
pub mod steel;
pub mod water;

pub use blast::{Blast, Headspace};
pub use cells::Venting;
pub use crown::{Brand, Crown};
pub use dust::{Bin, Burning, Dust};
pub use extinguisher::Extinguisher;
pub use grass::{Bed, Dead, Front};
pub use ignition::{Source, ignites};
pub use kindling::Kindling;
pub use pool::{Fuel, Pool};
pub use room::Room;
pub use solid::{Solid, Stuff};
pub use sparks::{Metal, Spark, lights_at};
pub use spill::Spill;
pub use steel::{Exposure, Made, Member, modulus_reduction, specific_heat, yield_reduction};
pub use water::Water;
