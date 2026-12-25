//! Soft ground through the terrain seam (`tyres.md` §5.2): the tyre on Bekker soil as Wong's rigid or elastic wheel
//! (Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.5.2; Wong & Reece 1967), its compaction resistance, its
//! shear thrust (Janosi–Hanamoto), lugs, bulldozing, slip-sinkage, and the commit back to terrain.

mod contact;
mod lugs;
mod mud;
mod shear;
#[cfg(test)]
mod tests;

pub use contact::{Mode, SoftTyre, Sunk, compaction, memory};
pub use lugs::Lugs;
pub use mud::Mud;
pub use shear::{commit, sunk_layout, thrust, thrust_and_trail, trail};
