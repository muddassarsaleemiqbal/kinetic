//! Relaxation as the series row (`tyres.md` §2.4; `tyres-tracks-rail.md` §4.2): the carcass's spring and damper in
//! series with the tread's damper, one implicit row in each direction at every speed, never divided by speed and never
//! handed off to static friction rows.
//!
//! This module gives the tyre's side of the rows: each step's compliance, bias and bound from the state the last step
//! solved, and the carcass's update from the force the solver found. Building their Jacobians on a wheel and solving
//! them in the wheel's block is the coupling's (`kn-couple-traction`, plan 1.14).

mod carcass;
mod gate;
#[cfg(test)]
mod rig;
mod row;
#[cfg(test)]
mod tests;
mod turn;

pub use carcass::{Carcass, CarcassStiffness};
pub use gate::{Transport, transport};
pub use row::{Ellipse, SeriesRows, zero_order_hold};
pub use turn::{TurnRow, bore_torque, spin_stiffness};
