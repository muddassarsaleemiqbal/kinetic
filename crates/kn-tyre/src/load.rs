//! How a tyre's grip, stiffness and rolling resistance follow its load, pressure, speed and camber (`tyres.md` §2.5).

mod camber;
mod grip;
mod rolling;
#[cfg(test)]
mod tests;

pub use camber::{Alignment, Camber, scrub_moment};
pub use grip::LoadLaw;
pub use rolling::{GILLESPIE_SPEED, RollingResistance};
