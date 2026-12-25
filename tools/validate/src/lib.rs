//! The validation cases of `docs/design/validation.md` (plan 1.04), each a circuit or a world built from
//! the engine's own elements and read against its hand value or its standard's band; and the comparison
//! with outside simulators, which solve the same case from a deck or a model the case writes.
//!
//! - **`cargo nextest`** runs every CI case (each in milliseconds), so `just ci` holds them. No outside tool is run there.
//! - **`just validate`** runs the longer Gate cases too, then every outside comparison whose tool is on this machine:
//!   ngspice for the electrical cases, and for the fluid and heat cases the models in Modelica, read by
//!   `models/flat.py` and integrated by SciPy, or by a Modelica compiler where `KINETIC_MODELICA` names one. A tool that
//!   is not here is reported as not run, never as passed.
//!
//!
//! # Adding a case
//!
//! A case is a `Case` in one of the domain modules under `cases/`, and it needs five things: an id,
//! a line saying what it checks, the published source its answer comes from, a `run` that builds the
//! thing from the engine's public parts and returns its readings, and an `outside` deck or model
//! that asks a solver the same question. The two rules worth stating are about the readings.
//!
//! **A reading is compared with a third thing, not with the engine.** `near` and `within` take the
//! value the source gives, worked out in the case from the source's own constants, and the outside
//! tool's answer is then held to that same value and tolerance. So a deck must not restate the
//! engine's answer: `AC-14` takes the load impedance from the standard's published voltage drop and
//! lets ngspice solve the network, and `MCH-01` takes the pendulum's exact angle from Jacobi's `sn`
//! rather than from either solver.
//!
//! **A tolerance is what the engine achieves, with room, not what is easy to pass.** When a case
//! comes back a hundred times inside its bound, tighten the bound: a reading that would pass however
//! wrong the engine went is not a check. Where the tolerance is set by the mathematics instead, as
//! in `MCH-06`, where the fast top's rate is the first term of an expansion, say so in the case's
//! own words so that the next reader does not tighten it by mistake.
//!
//! The outside tools are developers' only: nothing here is linked into the game, and none is needed to build it.

pub mod case;
pub mod cases;
pub mod elsewhere;
pub mod outside;
pub mod report;
mod rig;
