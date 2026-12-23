//! Clutches, brakes, freewheels and torque limiters (`machines-drivetrain.md` §2): each a row of the solver's own
//! active-set block, so a clutch locks exactly and slips at exactly its cap, with no chatter at 240 Hz (§2.1).

mod centrifugal;
mod diaphragm;
mod freewheel;
mod friction;
mod limiter;
mod overload;
mod plate;
mod servo;
mod wet;

pub use centrifugal::{Centrifugal, CentrifugalSpec};
pub use diaphragm::{Cover, Cushion, Diaphragm, Release};
pub use freewheel::Freewheel;
pub use friction::Stribeck;
pub use limiter::ShearBolt;
pub use overload::{CamClutch, CamClutchSpec, SlipClutch, SlipClutchSpec};
pub(crate) use plate::stuck;
pub use plate::{Clutch, ClutchSpec};
pub use servo::{AirServo, ServoSpec};
pub use wet::{WetClutch, WetSpec};
