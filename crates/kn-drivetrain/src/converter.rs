//! Hydrodynamic torque converters (`torque_converter`, `machines-drivetrain.md` §3.1): the pump's and turbine's
//! torques from the speed ratio, solved implicitly as a symmetric damper row between pump and turbine, diagonal drive
//! damping for the rest of their slopes, and the stator's reaction to the housing.

mod law;
mod unit;

pub use law::ConverterLaw;
pub use unit::Converter;
