//! What a control panel decides, with no network in it: the networks' elements and the machines' couplings give it what they measure and
//! do what it says.
//!
//! - [`timer`]: the on-delay, off-delay and pulse timers of IEC 61131-3, in a time relay or a controller's program.
//! - [`logic`]: a small programmable controller. Its [`Program`] is read from the text of IEC 61131-3's instruction list, checked before
//!   it runs, and scanned once a step.
//! - [`transfer`]: an automatic transfer switch's controller (IEC 60947-6-1), between the mains and a standby set.
//! - [`power_factor`]: a regulator that switches a bank's capacitor steps.
//!
//! It depends only on `kn-units`, `kn-math`, `serde` and `libm`.

pub mod logic;
pub mod power_factor;
pub mod timer;
pub mod transfer;

pub use logic::{Controller, Fault, Place, Program};
pub use power_factor::Regulator;
pub use timer::{Kind, Timer};
pub use transfer::{Position, Settings, Supply, Transfer, Window};
