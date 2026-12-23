//! Pneumatic tyres (`docs/design/tyres.md`; plan 1.11): what a tyre's contact patch gives its wheel, from the tyre's
//! size, pressure, temperature and wear and from the ground under it.
//!
//! The crate is the tyre's physics alone: no world, no bodies and no solver (`traction` group, rank 12). It gives the
//! forces of the anisotropic brush, the coefficients of the series rows a solver builds from them, the gas spring,
//! the heat, the wear and the water, the effective road under the patch, and soft ground through the terrain seam
//! (`kn-terrain-contact`). Coupling the rows to a vehicle's wheels is `kn-couple-traction`'s (plan 1.14).
//!
//! Every model cites its published source in its module's doc comment; nothing is taken from any game. The §7
//! validation cases are tests beside the models they check; `cases` lists where each lives.

pub mod brush;
#[cfg(test)]
mod cases;
pub mod castor;
pub mod envelope;
pub mod gas;
pub mod load;
pub mod patch;
#[cfg(test)]
mod reference;
pub mod relax;
pub mod road;
pub mod season;
pub mod size;
pub mod soft;
pub mod thermal;
pub mod wet;
