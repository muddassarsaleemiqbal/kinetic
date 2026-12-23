//! The air's coupling to the world (`docs/design/air-water-aero.md` §5.2 and §6.1; plan 1.21): what `kn-aero-surface`
//! and `kn-aero-duct` work out, put on bodies and into the heat networks.
//!
//! - [`body`]: a body's built shape and wings in the air, their wrench applied each step, the symmetric positive part
//!   of its velocity Jacobian handed to the physics as implicit damping and the rest left explicit.
//! - [`sprung`]: a wing that bends and twists, its strips on the panels that carry them, and the lag of its lift: flutter.
//! - [`boom`]: a lattice boom of welded members in the wind, by the crane codes' solidity and shielding.
//! - [`cables`]: an aeroplane's control cables, which stretch, hang loose in the cold and part.
//! - [`split`]: that split, a 6 × 6 symmetric eigendecomposition by Jacobi rotations.
//! - [`rotor`]: a rotor on a body, stepped at its carrier's motion and loading its spinning leaf, and a freewheel
//!   from an engine's shaft (plan 1.22).
//! - [`swash`]: the rods from a pilot's hands to the swashplate, which the blades' own moments bend and overpower.
//! - [`icing`]: the air's supercooled water grown as ice on wings and blades, its weight, and what the blades throw off.
//! - [`pitot`]: a pitot tube that ices over, and what the speed and height on its lines then read.
//! - [`hull`]: a hull's shell in the water, its hydrostatic pressure applied each step and the water it carries set
//!   as added inertia (plan 1.23).
//! - [`hold`]: the water in a hull's rooms, flooding, swinging and carried as the hull's payload.
//! - [`plating`]: a hull's plates, tired by every slam until they crack at their frames and let the sea in.
//! - [`sheet`]: ice on a lake that bears vehicles, and breaks into floes under them.
//! - [`berth`]: a boat alongside: her fenders, her lines and her cleats.
//! - [`bilge`]: a bilge pump on its boat's battery, its float switch, hose and outlet.
//! - [`wading`]: an engine's intake on a wading machine, the water it breathes drawn into its cylinders and a locked
//!   cylinder stopping its crank (plan 1.23).
//! - [`wiring`]: a wading machine's battery, fuse box and connectors, and the current the water takes from them.
//! - [`cooling`]: a cooling path's air fed through its stacked radiator cores in the heat network.

pub mod berth;
pub mod bilge;
pub mod body;
pub mod boom;
pub mod cables;
pub mod cooling;
pub mod crank;
pub mod deice;
pub mod foils;
pub mod governor;
pub mod hold;
pub mod hull;
pub mod icing;
pub mod pitot;
pub mod plating;
pub mod rotor;
pub mod sheet;
pub mod split;
pub mod sprung;
pub mod swash;
pub mod wading;
pub mod wash;
pub mod wiring;

pub use berth::{Fender, Held, Line};
pub use bilge::BilgePump;
pub use body::{AeroBody, Jet, Medium, Mounted};
pub use boom::{Cut, LatticeBoom, Member};
pub use cables::{CableRun, Wire};
pub use cooling::CoolingPath;
pub use crank::CrankNose;
pub use deice::{Boots, Mats};
pub use foils::{Arm, Flown, Hydrofoil};
pub use governor::{Governor, Hub};
pub use hold::Hold;
pub use hull::{HullBody, Swell};
pub use icing::{Thrown, icing};
pub use pitot::Pitot;
pub use plating::{Plating, PlatingSpec};
pub use rotor::{Piece, RotorMount, Strike, freewheel};
pub use sheet::IceSheet;
pub use split::Split;
pub use sprung::SprungWing;
pub use swash::ControlRun;
pub use wading::{EngineIntake, Lock};
pub use wash::Wash;
pub use wiring::Wiring;
