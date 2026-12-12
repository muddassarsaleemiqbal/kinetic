//! The fly jib on the boom's head: a lattice of welded steel tubes (`crate::lattice`), its faces crossed-laced, 30 bays
//! of 1.5 m (45 m), set
//! steep, 40° above the boom's line (75° above the horizontal), as a tele crane's lattice extension is pinned at its
//! offset for work at height. Welded to the head at its four chords' feet, it is one rigid part of the machine's tree
//! with the head (`kn-constraint`'s `rigidly_joined`): its 600 welds cost no rows of their own.
//!
//! Its tubes weigh about 3.4 t (2.7 t of chords, battens and Warren diagonals, and the crossing diagonals' 0.67 t).
//! Set steep, its weight's lever about the boom's foot adds about 0.6 MN·m to the boom's own 1 MN·m, which its
//! luffing cylinders hold at about 175 bar, under their counterbalance valves' 210 bar.

use kn_math::DVec3;
use kn_physics::BodyId;

use crate::lattice::{BRACE, Built, CHORD, Lattice};
use crate::rig::Rig;

/// The jib's bays, each bay's length and its section's width, m, and its angle above the horizontal, rad.
const BAYS: u32 = 30;
const BAY: f64 = 1.5;
const WIDTH: f64 = 1.0;
const ANGLE: f64 = 75.0 * core::f64::consts::PI / 180.0;

/// The jib on the boom head's adapter `head` (`frame::head_sheaves`), its feet's centre 1.6 m above the boom's tip
/// `tip` along the boom's `up`, inside the adapter.
pub(super) fn jib(rig: &mut Rig<'_>, head: BodyId, tip: DVec3, up: DVec3) -> Option<Built> {
    let lattice = Lattice { bays: BAYS, bay: BAY, width: WIDTH, chord: CHORD, brace: BRACE, crossed: true };
    let dir = DVec3::new(libm::cos(ANGLE), libm::sin(ANGLE), 0.0);
    let across = DVec3::new(-dir.y, dir.x, 0.0);
    // Its feet in the adapter, over the tip's sheaves.
    lattice.build(rig, head, tip + up * 1.6, (dir, across))
}
