//! The dips a jointed track sags into at its rails' ends (`rail.md` §6.1).
//!
//! Each joint is a cusp, `D e^(−|x| / R)` below the rails' datum at `x` from it: the shape FRA's track-geometry survey
//! fits jointed track with (Hamid, Rasmussen, Baluja and Yang, *Analytical Descriptions of Track Geometry Variations*,
//! FRA/ORD-83/03.1, 1983). The rails meet in it at an angle of `2 D / R`, and a wheel at speed `V` meets the second
//! rising at `2 D V / R`: the blow of a dipped joint (Jenkins, Stephenson, Clayton, Morland and Lyon, "The effect of
//! track and vehicle parameters on wheel/rail vertical dynamic forces", *Railway Engineering Journal* 3, 1974).

use kn_units::Meters;
use libm::{exp, floor};
use serde::{Deserialize, Serialize};

use super::network::{EdgeId, Side};

/// An edge's rail joints: every so far along it, the outer rail's past the inner's by the stagger.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Joints {
    /// Where the inner rail's first joint lies along the edge.
    pub first: Meters,
    /// A rail's length, from joint to joint: 18 m on old jointed track.
    pub every: Meters,
    /// How far past the inner rail's joints the outer's lie: none where they lie square across the track, half a rail
    /// where they are staggered.
    pub stagger: Meters,
    /// How deep a joint has sagged under traffic: a millimetre new, 5 to 15 on worn track.
    pub dip: Meters,
    /// The run over which the sag dies away: some half a metre to a metre and a half.
    pub run: Meters,
}

impl Joints {
    /// How far past the last joint `side`'s rail is at `station`, metres, of the length between two; `None` where the
    /// joints are not laid out.
    fn past(&self, side: Side, station: f64) -> Option<(f64, f64)> {
        let every = self.every.value();
        let shift = match side {
            Side::Inner => 0.0,
            Side::Outer => self.stagger.value(),
        };
        let at = (station - self.first.value() - shift) / every;
        (every > 0.0 && self.run.value() > 0.0 && at.is_finite()).then(|| ((at - floor(at)) * every, every))
    }

    /// How far `side`'s rail lies below the edge's datum at `station`: the sag of the joints either side of it.
    #[must_use]
    pub fn sag(&self, side: Side, station: Meters) -> Meters {
        let run = self.run.value();
        let sag = self.past(side, station.value()).map_or(0.0, |(x, every)| exp(-x / run) + exp((x - every) / run));
        Meters::new(self.dip.value() * sag)
    }

    /// Whether a joint of `side`'s rail lies between the stations `from` and `to`.
    #[must_use]
    pub fn between(&self, side: Side, from: Meters, to: Meters) -> bool {
        let (from, to) = (from.value().min(to.value()), from.value().max(to.value()));
        self.past(side, to).is_some_and(|(x, _)| x < to - from)
    }

    /// The angle its rails meet at in a joint.
    #[must_use]
    pub fn angle(&self) -> f64 {
        if self.run.value() > 0.0 { 2.0 * self.dip.value() / self.run.value() } else { 0.0 }
    }
}

/// An edge and its joints.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub(super) struct Jointed {
    pub edge: EdgeId,
    pub joints: Joints,
}
