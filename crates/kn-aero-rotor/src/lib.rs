//! Rotors and propellers (`docs/design/air-water-aero.md` §4): one blade-element kernel for helicopter main and tail
//! rotors and aircraft propellers, after Leishman (*Principles of Helicopter Aerodynamics*, 2nd ed., 2006) and
//! Johnson (*Rotorcraft Aeromechanics*, 2013).
//!
//! - [`Blade`]: the blades' shape, their section (`kn-aero-surface`'s 360° polar) and the stations they are read at.
//! - [`Axial`] and [`Hover`]: blade-element momentum in hover and axial climb, annulus by annulus with Prandtl's tip
//!   loss in the momentum balance, and the trim of collective to a thrust.
//! - [`ground`]: Cheeseman and Bennett's ground effect on the induced velocity.
//! - [`wake`]: the induced velocity through the vortex ring state, and how deep a rotor sits in it.

mod blade;
pub mod ground;
mod hover;
pub mod wake;

pub use blade::{Blade, MEASURED_SLOPE, Twist};
pub use hover::{Axial, Hover};
