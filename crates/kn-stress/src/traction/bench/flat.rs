//! Bench 1, the flat-track tyre rig (`tyres-tracks-rail.md` §8.2): one wheel held on a moving belt under a set load,
//! its slip ratio or slip angle swept slowly to and fro, and everything its tyre answers with read as it goes.
//!
//! - **What is solved:** the rig holds the load, so the tyre's deflection follows from its pressure (Rhyne's gas
//!   spring), and the pressure from the air in it, that air's temperature and the room the deflection leaves it. The
//!   belt's speed and the slip set give the brush's force and aligning moment at Savkoor's sliding friction, with the
//!   carcass's scrub on the moment. The sliding and the rolling resistance heat the tread, the carcass and the gas
//!   (`kn_tyre::thermal`), which move the grip and the pressure, and the sliding work wears the tread.
//! - **Steady slip:** the sweep takes 3 s from rest to its end, 0.1 a second in slip ratio and 4° a second in slip
//!   angle. A car tyre relaxes over about 0.4 m, 24 ms at 60 km/h, so at each instant the force is the steady one and
//!   the rig leaves the relaxation out (`docs/decisions.md` §489).
//! - **Grounds:** dry asphalt; asphalt under 2 mm of water, where the tread drains and then planes; a 50 mm kerb,
//!   crossed at a walk at the same load, where the tandem cams give the wheel's rise and the kerb's push; and wet heavy
//!   clay 150 mm deep over a hard pan (Wong's 40 % row), where the tyre sinks, shears the clay by Janosi's law and pays
//!   its compaction.
//! - **Air:** a 5 mm nail hole or an opened valve empties it as an orifice (ISO 6358). Under its bead's unseating
//!   pressure enough side force pulls the bead off its seat, and the rest of the air goes through the gap.

mod rig;
mod setting;
#[cfg(test)]
mod tests;

pub use rig::{FlatTrack, Reading, Wheel};
pub use setting::{Ground, Specimen, Sweep};
