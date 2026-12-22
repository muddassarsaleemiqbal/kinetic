//! Cooling air (`docs/design/air-water-aero.md` §5; plan 1.21): the air a fan and the car's speed push through a
//! grille, shutters and the stacked cores of a radiator, the fan's shaft torque, and the viscous clutch that drives it.
//!
//! - [`fan`]: a fan's pressure rise and shaft torque from its dimensionless curve and the affinity laws.
//! - [`duct`]: the cooling path's losses, ram air and its operating point, in closed form.
//! - [`clutch`]: a viscous fan clutch whose drag rises as the air leaving the core warms its bimetal spring.
//! - [`wading`]: the path part under water: a fan that water stops, and the blades it bends.
//!
//! The crate is the air's flow alone (`airwater` group): the caller passes the mass flow and the air's temperature on
//! to each core (`kn-net-heat`'s `CrossFlowExchanger`) and the torque to the fan's shaft.

pub mod clutch;
pub mod duct;
pub mod fan;
pub mod wading;

pub use clutch::ViscousClutch;
pub use duct::{Duct, Operating};
pub use fan::Fan;
pub use wading::{Bent, Blades, Dip, Waded};
