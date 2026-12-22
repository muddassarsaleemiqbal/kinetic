//! A wheelset on the film its rail heads carry (`rail.md` §3.1): it grips by the film under it, takes some of it along as
//! it passes, and a sander before it lays sand.
//!
//! Where the network keeps an edge's heads (`kn_rail_network::Heads`), the treads' friction is that of the film where the
//! wheelset stands ([`Adhesion::over`]); elsewhere it is the caller's own (`Rails::head`). [`Wheelset::wear_track`] scrubs
//! the film by the distance rolled, so the second axle over a wet or leafy rail grips a little better than the first.
//!
//! A flange that rubs the gauge face takes and leaves grease there (`Heads::rub`), and slides on it by how much of the two is covered. A
//! [`Lubricator`] by the track lays it before a curve, whose flanges carry it round.

use kn_rail::creep::Adhesion;
use kn_rail_network::{EdgeId, Heading, Network, Side};
use kn_units::{Kilograms, KilogramsPerSecond, Meters, Seconds};

use super::wheelset::{Rails, Wheelset};

/// How far before its wheel a sander's nozzle lays its sand, m: close before the contact, so that wind does not take it.
const BEFORE: f64 = 0.3;

/// The grease that covers a stretch of gauge face as long as a cell of `Heads`, kg: a film of 20 µm, 30 mm high, 2 m long, at 900 kg/m³ (estimates).
const COVERS: f64 = 1.1e-3;

impl Wheelset {
    /// The rail heads' friction under the treads.
    pub(super) fn head(&self, rails: &Rails<'_>) -> Adhesion {
        rails.network.heads(self.cursor.edge).map_or(rails.head, |heads| {
            let film = heads.at(self.cursor.station);
            Adhesion::over(film.water, film.leaves, film.sand)
        })
    }

    /// The gauge faces' friction on the left and the right flange, with the grease the two carry.
    pub(super) fn faces(&self, rails: &Rails<'_>) -> [Adhesion; 2] {
        let heads = rails.network.heads(self.cursor.edge);
        let mut faces = [rails.flange; 2];
        for ((face, side), on) in faces.iter_mut().zip([Side::Inner, Side::Outer]).zip(self.grease) {
            // Both films are in the contact.
            let film = heads.map_or(0.0, |h| h.grease(side, self.cursor.station)) + on;
            *face = face.greased(film);
        }
        faces
    }

    /// How much of each flange, the left's and the right's, lies under grease, 0 to 1.
    #[must_use]
    pub const fn greased(&self) -> [f64; 2] {
        self.grease
    }

    /// Takes some of the film along from what it rolled over in the last step, and shares the grease with the rail its flange rubs.
    pub(super) fn scrub(&mut self, network: &mut Network) {
        let rubs = self.flange_loads().map(|n| n.value() > 0.0);
        let ran = Meters::new(self.ran);
        if let Some(heads) = network.heads_mut(self.cursor.edge) {
            heads.scrub(self.cursor.station, ran);
            for ((on, side), rubs) in self.grease.iter_mut().zip([Side::Inner, Side::Outer]).zip(rubs) {
                if rubs {
                    *on = heads.rub(side, self.cursor.station, ran, *on);
                }
            }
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

/// A trackside lubricator: a bar along the gauge face of one rail that pumps grease on to it as each axle passes, set before a sharp curve
/// (`catalogue/rail.md`).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Lubricator {
    /// The edge it stands on, which must keep its heads.
    pub edge: EdgeId,
    /// Where along it.
    pub station: Meters,
    /// The rail it greases.
    pub side: Side,
    /// The grease left in its tank, and what it pumps for each axle.
    pub grease: Kilograms,
    /// That.
    pub each: Kilograms,
}

impl Lubricator {
    /// After the step: pumps where `wheelset` has just rolled over its bar. Whether it did.
    pub fn step(&mut self, network: &mut Network, wheelset: &Wheelset) -> bool {
        let (cursor, ran) = (wheelset.cursor, wheelset.ran);
        if cursor.edge != self.edge || wheelset.derailed || ran <= 0.0 || self.grease.value() <= 0.0 {
            return false;
        }
        // Within half a step's roll either side of it: once a pass, whichever way.
        let past = (cursor.station - self.station).value();
        if !(-0.5 * ran..0.5 * ran).contains(&past) {
            return false;
        }
        let Some(heads) = network.heads_mut(self.edge) else { return false };
        let pumped = self.each.value().min(self.grease.value());
        self.grease = Kilograms::new(self.grease.value() - pumped);
        let there = heads.grease(self.side, self.station);
        heads.lubricate(self.side, self.station, there + pumped / COVERS);
        true
    }
}
