//! The traction lab's benches (`tyres-tracks-rail.md` §8.2, plan 1.14), each a small rig stepped a 60 fps frame at a
//! time and read, with nothing of the game in it: `kn-lab-traction` draws them and shows their readings.
//!
//! - **Bench 1** ([`flat`]): the flat-track tyre rig, one loaded wheel swept through slip on a moving belt.
//! - **Bench 2** ([`car`]): a sedan, a sports coupe, a pickup and a truck through a lane change, round a skidpad, braked,
//!   parked on a slope or driven by hand.
//! - **Bench 3** ([`crawl`]): a crawler excavator and a bulldozer driving and turning on loam, mud and a side slope,
//!   their tracks held on by their adjusters' grease until it is let out.
//! - **Bench 4** ([`drawbar`]): a tractor's drawbar test on concrete and loam, its tyres at 1.6 bar or let down to 0.8.
//! - **Bench 5** ([`rail`]): a wheelset swaying on its cones, a train pulling through leaves, a flange climbing in a
//!   curve and a turnout thrown under a wagon.
//! - **Bench 9** ([`haul`]): a laden articulated hauler down a long hill, on its retarder or on its brakes.

pub mod car;
pub mod corner;
pub mod crawl;
pub mod drawbar;
pub mod flat;
pub mod haul;
pub mod rail;
