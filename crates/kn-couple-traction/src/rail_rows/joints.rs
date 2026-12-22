//! A wheel over jointed track's dips and rough track's wander (`rail.md` §6.1).
//!
//! Each rail sags at its joints (`kn_rail_network::Joints`), and a wheel follows its own rail down and up again. Its
//! contact leans with the rail's slope, taken over the station the wheel covers in the step, so that the rows meet the
//! rail where it lies at the step's end: at 30 m/s a wheel covers an eighth of a metre in a step, over which a rail
//! climbs out of a joint by a millimetre, ten times what the contact is pressed in by. The blow in the joint's own
//! corner is read by [`Wheelset::blows`]. Track that has settled out of true (`kn_rail_network::Roughness`) takes each
//! rail down and aside with it the same way. Across a crossing's gap the wheel on the broken rail sinks and is thrown up
//! by the nose (`kn_rail_network::Crossing::sag`).

use kn_rail_network::Side;
use kn_units::Meters;

use super::wheelset::{Rails, Wheelset};

/// The least a wheel covers in a step for its rail's slope to be read, m.
const STILL: f64 = 1e-9;

/// A rail's lie at a wheel over the coming step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Dip {
    /// How far below the edge's datum it lies at the step's start.
    pub sag: f64,
    /// How steeply it falls along the edge's stations, on the mean over the step.
    pub slope: f64,
    /// How far to the track's lateral it lies, and how fast it goes that way along the edge's stations.
    pub aside: f64,
    pub bend: f64,
    /// How fast the wheel strikes a joint in the step: zero where it meets none.
    pub blow: f64,
}

impl Wheelset {
    /// The left rail's lie and the right's as the wheelset covers `travel` along the edge's stations.
    pub(super) fn dips(&self, rails: &Rails<'_>, travel: f64, dt: f64) -> [Dip; 2] {
        let (network, edge) = (rails.network, self.cursor.edge);
        let joints = network.joints(edge);
        let (from, to) = (self.cursor.station, self.cursor.station + Meters::new(travel));
        let moves = travel.abs() > STILL;
        // A rail's height down and its lie aside at a station.
        let lies = |side, at| {
            let lie = network.lie(edge, side, at).unwrap_or_default();
            let gap = network.crossings_at(edge, at).find(|c| c.side == side).map_or(0.0, |c| c.sag(at).value());
            (joints.map_or(0.0, |j| j.sag(side, at).value()) + lie.down.value() + gap, lie.aside.value())
        };
        [Side::Inner, Side::Outer].map(|side| {
            let (sag, aside) = lies(side, from);
            let (slope, bend) = if moves {
                let (next, beside) = lies(side, to);
                ((next - sag) / travel, (beside - aside) / travel)
            } else {
                (0.0, 0.0)
            };
            let struck = joints.filter(|j| j.between(side, from, to)).map_or(0.0, kn_rail_network::Joints::angle);
            let (low, high) = (from.min(to), from.max(to));
            let nose = network.crossings().iter().filter(|c| c.edge == edge && c.side == side);
            let nose = nose.filter(|c| low < c.middle() && c.middle() <= high).map(kn_rail_network::Crossing::angle);
            let bent = struck + nose.sum::<f64>();
            Dip { sag, slope, aside, bend, blow: if moves && dt > 0.0 { bent * travel.abs() / dt } else { 0.0 } }
        })
    }
}
