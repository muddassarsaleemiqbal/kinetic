//! A wheelset on the film its rail heads carry (`rail.md` §3.1): it grips by the film under it, takes some of it along as
//! it passes, and a sander before it lays sand.
//!
//! Where the network keeps an edge's heads (`kn_rail_network::Heads`), the treads' friction is that of the film where the
//! wheelset stands ([`Adhesion::over`]); elsewhere it is the caller's own (`Rails::head`). [`Wheelset::wear_track`] scrubs
//! the film by the distance rolled, so the second axle over a wet or leafy rail grips a little better than the first.

use kn_rail::creep::Adhesion;
use kn_rail_network::{Heading, Network};
use kn_units::{Kilograms, KilogramsPerSecond, Meters, Seconds};

use super::wheelset::{Rails, Wheelset};

/// How far before its wheel a sander's nozzle lays its sand, m: close before the contact, so that wind does not take it.
const BEFORE: f64 = 0.3;

impl Wheelset {
    /// The rail heads' friction under the treads.
    pub(super) fn head(&self, rails: &Rails<'_>) -> Adhesion {
        rails.network.heads(self.cursor.edge).map_or(rails.head, |heads| {
            let film = heads.at(self.cursor.station);
            Adhesion::over(film.water, film.leaves, film.sand)
        })
    }

    /// Takes some of the film along from what it rolled over in the last step.
    pub(super) fn scrub(&self, network: &mut Network) {
        if let Some(heads) = network.heads_mut(self.cursor.edge) {
            heads.scrub(self.cursor.station, Meters::new(self.ran));
        }
    }
}

/// A sander: a box of sand and a nozzle before each wheel of one wheelset, opened by the driver or by the wheel-slip
/// guard (`catalogue/rail.md`).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Sander {
    /// The sand left in its box.
    pub sand: Kilograms,
    /// What each of its two nozzles blows: 0.5 to 1.5 kg a minute.
    pub rate: KilogramsPerSecond,
    /// Whether it is open.
    pub open: bool,
}

impl Sander {
    /// A step of `dt`: lays sand on `network`'s heads before `wheelset` as it rolls `forward` along its cursor's heading
    /// or back. Call it after the step. Nothing is laid at a stand, on an edge that keeps no heads, or off the rails.
    pub fn step(&mut self, network: &mut Network, (wheelset, forward): (&Wheelset, bool), dt: Seconds) {
        if !self.open || self.sand.value() <= 0.0 || wheelset.ran <= 0.0 || wheelset.derailed {
            return;
        }
        let cursor = wheelset.cursor;
        let Some(heads) = network.heads_mut(cursor.edge) else { return };
        let up = (cursor.heading == Heading::Up) == forward;
        let station = cursor.station + Meters::new(if up { BEFORE } else { -BEFORE });
        let nozzle = (self.rate.value() * dt.value()).min(0.5 * self.sand.value());
        self.sand = Kilograms::new(self.sand.value() - 2.0 * nozzle);
        // Each rail gets one nozzle's sand; the film is what lies on either.
        heads.sand(station, Kilograms::new(nozzle));
    }
}
