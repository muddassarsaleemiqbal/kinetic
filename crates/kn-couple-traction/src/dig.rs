//! A slipping tread digs itself in (`terrain.md` §3.3; Reece 1965; Lyasko, *J. Terramechanics* 47(1), 2010).
//!
//! It carries the soil under it back as it shears it, and comes down into where that was: past the depth `z₀` its load
//! alone sinks it to by `z_s = k_s z₀ i / (1 − min(i, 0.92))` at slip `i`, no faster than its lugs sweep the soil out,
//! `α |v_slip|` ([`kn_terrain_contact::slip_sinkage`], [`excavation_limit`]), and by no more than [`DUG`] of `z₀`. `z₀` is read from the soil's own law and
//! not from how deep it stands, so a second tread in the first one's rut does not take the first's digging for its own
//! sinkage and dig as much again.

use kn_math::DVec3;
use kn_terrain::{Edit, cell_middle};
use kn_terrain_contact::{excavation_limit, slip_sinkage};
use kn_terrain_world::{CELL, CellPos, UNIT};
use kn_units::{Meters, MetersPerSecond};

/// The most a slipping tread digs under its load's own sinkage `z₀`, over `z₀`: what a grousered track sheared over
/// silty sand came to however far it slipped, at three densities and three loads (Baek et al., *Applied Sciences*
/// 10(9), 2020, 3175, eq. 6).
const DUG: f64 = 2.78;

/// What `load` stands on the soil at once past every bounce: `was`, a step of `h` seconds on, over the last second or so.
/// Read from the load itself, a tyre's own bounce on its carcass dug it as deep as its heaviest moment would press it.
pub(crate) fn standing_load(was: f64, load: f64, h: f64) -> f64 {
    was + (load - was) * h.clamp(0.0, 1.0)
}

/// How a tread moves over the ground: the ground's speed past it along its heading, the tread's own, and the step's length.
/// It digs by how much the two differ. Scuffed sideways it ploughs a berm up, which is not this law's.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Slipping {
    pub ground: f64,
    pub tread: f64,
    pub step: f64,
}

impl Slipping {
    /// The way along `heading` that a driving tread, faster than its ground, carries its soil: back from under it. `None`
    /// for a braked one: what it scrapes up it runs over the next moment, and only what it squeezes out beside it stays.
    pub fn throws(&self, heading: DVec3) -> Option<DVec3> {
        (self.tread.abs() > self.ground.abs()).then(|| heading * (self.ground - self.tread).signum())
    }
}

/// How far a tread standing `depth` under the virgin ground goes down this step as it slips: its load alone sinks it to
/// `alone`, its soil's coefficient is `k`, and it hangs on its belly at `most`. A tread that slips less than the
/// ground's 40 µm unit in a step carries nothing: a parked machine rocks on its soil by less, and would dig itself in.
pub(crate) fn deeper(depth: f64, (alone, k, most): (Meters, f64, f64), moves: Slipping) -> f64 {
    let slip = (moves.ground - moves.tread).abs();
    let fastest = moves.ground.abs().max(moves.tread.abs());
    if k <= 0.0 || fastest <= 0.0 || slip * moves.step < UNIT.value() {
        return 0.0;
    }
    let ratio = (slip / fastest).min(1.0);
    let room = Meters::new((most - alone.value()).min(DUG * alone.value()).max(0.0));
    let to = alone.value() + slip_sinkage(alone, ratio, k, room).value();
    (to - depth).clamp(0.0, excavation_limit(MetersPerSecond::new(slip)).value() * moves.step)
}

/// A rut's `edits` as a driving tread's digging: the soil over each cell's floor goes the way `out` (level) that the tread
/// carries it, to just past the tread's end, `end` along `out` from the world's origin.
pub(crate) fn dug_out(edits: Vec<Edit>, (out, end): (DVec3, f64)) -> impl Iterator<Item = Edit> {
    let past = end + 0.5 * CELL.value();
    edits.into_iter().filter_map(move |edit| match edit {
        Edit::Press { cell, floor, pressure, .. } => {
            let middle = cell_middle(cell);
            let at = middle + out * (past - middle.dot(out)).max(CELL.value());
            Some(Edit::Dig { cell, floor, pressure, to: CellPos::under(Meters::new(at.x), Meters::new(at.z)) })
        }
        _ => None,
    })
}
