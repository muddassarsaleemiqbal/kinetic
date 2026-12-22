//! The validation cases of `docs/design/validation.md` (plan 1.04), each a circuit built from the engine's own elements
//! and read against its hand value or its standard's band; and the comparison with outside simulators, which solve the
//! same case from a deck or a model the case writes.
//!
//! - **`cargo nextest`** runs every CI case (each in milliseconds), so `just ci` holds them. No outside tool is run there.
//! - **`just validate`** runs the longer Gate cases too, then every outside comparison whose tool is on this machine:
//!   ngspice for the electrical cases, and for the fluid and heat cases the models in Modelica, read by
//!   `models/flat.py` and integrated by SciPy, or by a Modelica compiler where `KINETIC_MODELICA` names one. A tool that
//!   is not here is reported as not run, never as passed.
//!
//! The outside tools are developers' only: nothing here is linked into the game, and none is needed to build it.

pub mod case;
pub mod cases;
pub mod elsewhere;
pub mod outside;
pub mod report;
mod rig;
