//! The base every physics solver builds on (plan, section 19.2: solvers, physics): a body's record
//! ([`BodyEntry`]: its shape, material, collider and where it lives), [`Material`]s from handbook values, the
//! [`MassProperties`] a shape and material give, several parts welded into one ([`Assembly`]), rigid placements ([`Pose`]), spatial vector algebra
//! ([`spatial`]) and the step's phase timer ([`profile`]).
//!
//! It depends only on the foundation (`kn-units`, `kn-math`, `kn-geom`). No Bevy.

mod assembly;
mod body;
mod film;
mod mass;
mod material;
mod pose;
pub mod spatial;

pub use assembly::{Assembly, combined, steiner};
pub use body::{BodyEntry, Place, Rides};
pub use film::{Film, friction};
pub use kn_math::profile;
pub use mass::MassProperties;
pub use material::Material;
pub use pose::Pose;
pub use spatial::{Si, Sv};
