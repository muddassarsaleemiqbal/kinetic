//! Rotors and propellers (`docs/design/air-water-aero.md` §4): one blade-element kernel for helicopter main and tail
//! rotors and aircraft propellers, after Leishman (*Principles of Helicopter Aerodynamics*, 2nd ed., 2006) and
//! Johnson (*Rotorcraft Aeromechanics*, 2013).
//!
//! - [`Blade`]: the blades' shape, their section (`kn-aero-surface`'s 360° polar) and the stations they are read at.
//! - [`Axial`] and [`Hover`]: blade-element momentum in hover and axial climb, annulus by annulus with Prandtl's tip
//!   loss in the momentum balance, and the trim of collective to a thrust.
//! - [`ground`]: Cheeseman and Bennett's ground effect on the induced velocity.
//! - [`Propagator`]: the exact step of the blade's flap as a damped oscillator.
//! - [`Inflow`]: Pitt and Peters's three-state dynamic inflow.
//! - [`Rotor`] and [`State`]: a whole rotor stepped in time in the hub's axes, its blades flapping, and the wrench
//!   the air puts on the hub; [`State::accrete`] ices its blades and [`Shed`] is the ice they throw off.
//! - [`wake`]: the induced velocity through the vortex ring state, and how deep a rotor sits in it.

mod blade;
mod flap;
pub mod ground;
mod hover;
mod inflow;
pub mod lag;
mod rotor;
pub mod wake;

pub use blade::{Blade, MEASURED_INDUCED, Twist, measured_slope};
pub use flap::Propagator;
pub use hover::{Axial, Hover};
pub use inflow::{Inflow, MASS_HARMONIC, MASS_MEAN};
pub use rotor::{BladeSet, Controls, Flap, Hub, Links, Motion, Rotor, Shed, State, bond, tip_factor};
