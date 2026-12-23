//! Tools in soil (`terrain.md` §4; plan 1.09): Reece's fundamental earthmoving equation over McKyes's planar wedge
//! and McKyes–Ali's side crescents, with Swick–Perumpral's speed term and a fixed-cost search for the failure plane, and the
//! ground a blunt tip bears on;
//! a bucket's ISO 7451 struck and heaped capacity; Beverloo's granular discharge; the swept-volume cut; a blade's
//! pile and mouldboard; a plough body's share, mouldboard and landside; a ripper shank's crescent and lateral failure
//! (Godwin and Spoor); a power harrow's rotors; what holds a tool's leg to its work and lets it over a stone; a vibratory
//! roller's drum; a disc mower's cutter bar; and the root a lip has met.

mod blade;
mod bucket;
mod cutterbar;
mod cutting;
mod disc;
mod discharge;
mod drum;
mod harrow;
mod leg;
mod plough;
mod ripper;
mod root;
mod sweep;

pub use blade::{BladeForce, Pile, blade};
pub use bucket::{heap_volume, heaped_volume};
pub use cutterbar::{CutterDisc, Cutterbar, CutterbarSpec, Struck, Sward};
pub use cutting::{Cut, CutFactors, MAX_RAKE, Tool, cut, cut_factors, tip};
pub use disc::{Disc, DiscForce};
pub use discharge::{BEVERLOO_C, BEVERLOO_K, arch, circular_discharge, slot_discharge};
pub use drum::{Bed, Drum, Goes, Shaking};
pub use harrow::{Rotors, Stirred};
pub use leg::{Bolt, Guard, Push, Strut};
pub use plough::{PloughBody, PloughForce, plough};
pub use ripper::{RipForce, lateral_factors, rip};
pub use root::{Holds, RootWood, Snag};
pub use sweep::{CellIndex, Passed, Stroke};
