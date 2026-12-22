//! A wheel over jointed track's dips (`rail.md` §6.1).
//!
//! Each rail sags at its joints (`kn_rail_network::Joints`), and a wheel follows its own rail down and up again. Its
//! contact leans with the rail's slope, taken over the station the wheel covers in the step, so that the rows meet the
//! rail where it lies at the step's end: at 30 m/s a wheel covers an eighth of a metre in a step, over which a rail
//! climbs out of a joint by a millimetre, ten times what the contact is pressed in by. The blow in the joint's own
//! corner is read by [`Wheelset::blows`].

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
    /// How fast the wheel strikes a joint in the step: zero where it meets none.
    pub blow: f64,
}

impl Wheelset {
    /// The left rail's lie and the right's as the wheelset covers `travel` along the edge's stations.
    pub(super) fn dips(&self, rails: &Rails<'_>, travel: f64, dt: f64) -> [Dip; 2] {
        let Some(joints) = rails.network.joints(self.cursor.edge) else { return [Dip::default(); 2] };
        let (from, to) = (self.cursor.station, self.cursor.station + Meters::new(travel));
        [Side::Inner, Side::Outer].map(|side| {
            let sag = joints.sag(side, from).value();
            let moves = travel.abs() > STILL;
            let slope = if moves { (joints.sag(side, to).value() - sag) / travel } else { 0.0 };
            let strikes = moves && dt > 0.0 && joints.between(side, from, to);
            Dip { sag, slope, blow: if strikes { joints.angle() * travel.abs() / dt } else { 0.0 } }
        })
    }
}
