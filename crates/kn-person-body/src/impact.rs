//! Impacts on the body: the Head Injury Criterion and the severity of a blow from its speed and the surfaces met
//! (`person-body-balance.md` §4.3).
//!
//! The solver's own head acceleration is not used: a head striking concrete stops in 2–6 ms, shorter than a 4.17 ms
//! step, against a 60 Hz contact spring, so its HIC is the same on every surface and changes 4.6 times between 240 and
//! 960 Hz (`prevalidate-person.md` §2.5). The severity is instead read from the normal impact speed at first contact,
//! which the solver gives exactly, and a table with one contact stiffness per surface pair ([`SurfacePair`]).

mod event;
mod hic;
mod severity;

pub use event::{ImpactEvent, REPORTED_IMPULSE, SEVERE_HIC};
pub use hic::{HALF_SINE, HALF_SINE_SPAN, WINDOW, hic15};
pub use severity::{Severity, SurfacePair};

#[cfg(test)]
mod tests;
