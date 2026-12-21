//! The traction lab's benches (`tyres-tracks-rail.md` §8.2, plan 1.14), each a small rig stepped a 60 fps frame at a
//! time and read, with nothing of the game in it: `kn-lab-traction` draws them and shows their readings.
//!
//! - **Bench 1** ([`flat`]): the flat-track tyre rig, one loaded wheel swept through slip on a moving belt.
//! - **Bench 2** ([`car`]): a sedan, a sports coupe, a pickup and a truck through a lane change, round a skidpad, braked,
//!   parked on a slope or driven by hand.
//! - **Bench 5** ([`rail`]): a wheelset swaying on its cones, a train pulling through leaves, a flange climbing in a
//!   curve and a turnout thrown under a wagon.

pub mod car;
pub mod flat;
pub mod rail;
