//! The traction lab's benches (`tyres-tracks-rail.md` §8.2, plan 1.14), each a small rig stepped a 60 fps frame at a
//! time and read, with nothing of the game in it: `kn-lab-traction` draws them and shows their readings.
//!
//! - **Bench 1** ([`flat`]): the flat-track tyre rig, one loaded wheel swept through slip on a moving belt.

pub mod flat;
