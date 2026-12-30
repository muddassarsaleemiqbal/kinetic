//! The coupling between the terrain and the multibody world (`docs/design/terrain.md` §6; plan 1.10): soft ground's
//! support as one elastoplastic row per pad, so a stiff soil never rings a light wheel at 240 Hz and a heavy load
//! yields onto Bekker's virgin curve without floating above firm clay; a tool's lip as a resisting row capped at
//! Reece's draft, so a weak drive stalls against the bank and a strong one cuts at its own speed; the soil it cuts
//! comes out of the bank into a ledger at its exact mass, and rides on its body as a payload;
//! a rigid body rests on the ground's columns through one-sided rows and Coulomb's friction; a track's road wheel
//! sinks rigid-plastically on Bekker's curve and leaves its rut, the ground remembering its load; and a bucket hands its
//! cuts to the terrain step as sorted commits, carries what the terrain took for it and pours it as parcels; and a
//! ripper's shank or a plough's body breaks the ground it passes through and lays it back loose, in place or turned;
//! the leg such a tool hangs on lets it over a stone and sets it again, or snaps its bolt ([`Leg`]);
//! a coulter or a gang of a harrow's blades rolls through it, turned by it ([`Discs`]);
//! a hand shovel goes in along its own face, is levered up and lifted with what it cut ([`Shovel`]);
//! the tree roots a bucket's lip runs into hold it until they part ([`Rooted`]);
//! a tree turned out by its roots takes a bowl of it along ([`Uprooted`]);
//! its teeth or edge wear on the way and pull harder blunt ([`Teeth`]);
//! and sheet piles, trench boxes and walls hold faces up and carry the soil's push ([`Shoring`]);
//! a hopper lets its soil out through a gate, or stands arched over it ([`Hopper`]);
//! and the rain standing on the ground runs over it, cuts it and lets its soil down again ([`Drainage`]);
//! and a sea, a lake or a river soaks the ground it stands on, which then bears less and caves sooner ([`soak`]);
//! and a hillside filled by rain slides off its firm ground, runs down and lies where it stops ([`Landslide`]);
//! and the ground water under it fills a pit dug below its table ([`Groundwater`]) for a pump to draw from ([`Sump`]);
//! and a vibratory roller's drum packs what is laid by its blows ([`Vibrator`]).

mod blade;
mod boulders;
mod bucket;
mod climb;
mod cutter;
mod discs;
mod drainage;
mod footing;
mod groundwater;
mod hopper;
mod landslide;
mod leg;
mod load;
mod pad;
mod plate;
mod rest;
mod rooted;
mod scoop;
mod shoe;
mod shore;
mod shovel;
mod slump;
mod soak;
mod take;
mod teeth;
mod tine;
mod vibrator;

pub use blade::Blade;
pub use boulders::{Boulders, Stone, StoneKey, Stones, fragments, halving};
pub use bucket::Bucket;
pub use cutter::Cutter;
pub use discs::Discs;
pub use drainage::{Drainage, DrainageSaved, erodible};
pub use footing::{Bearing, Spread};
pub use groundwater::{Groundwater, Sump};
pub use hopper::{Hopper, Outlet};
pub use landslide::{Going, Landslide};
pub use leg::Leg;
pub use load::{BedLoad, Floor, Load};
pub use pad::{Ground, Pad};
pub use plate::Uprooted;
pub use rest::Rest;
pub use rooted::{Root, Rooted};
pub use shoe::{Shoe, TrackDetail};
pub use shore::{Plate, Shoring};
pub use shovel::{Hold, Shovel, ShovelBlade};
pub use slump::{Clay, Slump, Strip};
pub use soak::soak;
pub use take::{Taken, take};
pub use teeth::{Teeth, Tooth};
pub use tine::{Throw, Tine};
pub use vibrator::Vibrator;
