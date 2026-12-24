//! A wheelset over a crossing and beside a check rail (`rail.md` §6.2; issue #128).
//!
//! - **The gap:** across a crossing's gap the broken rail has no gauge face, so its wheel's flange places (those
//!   steeper than [`FLANGE`]) touch nothing there; the tread runs on over the wing rail.
//! - **The nose:** the nose's gauge line is the broken rail's. A wheel shifted towards it so far that its flange
//!   passes that line picks the nose: as built that is the shift at which the contact table puts the wheel on its
//!   flange, less half of any back-to-back distance over the 1,360 mm it was built to (a wider wheelset carries each
//!   flange further out). It is reported ([`Wheelset::picked_nose`]), and the wheel, on the nose's wrong side, runs up over
//!   it and off: the wheelset has derailed.
//! - **The check rail:** beside the other running rail, its face `c` (the flangeway) inside that rail's gauge face,
//!   it meets the back of that rail's wheel's flange, `B_b / 2` from the wheelset's centre, so the wheelset can shift
//!   towards the broken rail by at most `c − (G − B_b) / 2` (`G` the gauge). It is a one-sided rigid row on the
//!   wheelset at the back of that flange, a rail's head against the flange's back, pushing it back towards its rail.
//!   With the flangeway and `B_b` in gauge the flange stays short of the nose; with the check rail gone, or `B_b`
//!   wide, it can reach it (EN 13232-3; Iwnicki, *Handbook of Railway Vehicle Dynamics*, 2006, ch. 4).

use kn_math::DVec3;
use kn_physics::{Burden, ExternalKind, RowSide};
use kn_rail::table::ContactTable;
use kn_rail_network::{CheckRail, Side};

use super::wheelset::{IDLE_NORMAL, Rails, Wheelset};

/// A standard-gauge wheelset's back-to-back distance as built, m (EN 13260: 1,360 mm).
pub(super) const BACK_TO_BACK: f64 = 1.360;
/// The contact angle above which a wheel's place is on its flange, rad (about 29°; a tread's cone is a few degrees).
pub(super) const FLANGE: f64 = 0.5;

/// A rail's side as a sign along the track's lateral: the inner rail lies towards it.
pub(super) const fn sign(side: Side) -> f64 {
    match side {
        Side::Inner => 1.0,
        Side::Outer => -1.0,
    }
}

/// The shift towards the wheel on `side` (a sign) at which the table puts that wheel on its flange: the least shift
/// that way whose contact on that wheel is steeper than [`FLANGE`]; the table's reach if none is.
pub(super) fn flange_shift(table: &ContactTable, side: f64) -> f64 {
    table
        .entries()
        .iter()
        .filter_map(|e| {
            let (toward, angle) = if side > 0.0 {
                (e.shift.value(), e.left.angle.value())
            } else {
                (-e.shift.value(), e.right.angle.value())
            };
            (toward > 0.0 && angle > FLANGE).then_some(toward)
        })
        .fold(table.reach().value(), f64::min)
}

/// The track under a wheelset: its centreline point, lateral, up and gauge.
pub(super) struct Track {
    pub point: DVec3,
    pub lateral: DVec3,
    pub up: DVec3,
    pub gauge: f64,
}

impl Wheelset {
    /// The track under the wheelset's cursor, where `prepare` has just rolled it.
    pub(super) fn track(&self, rails: &Rails<'_>) -> Option<Track> {
        let f = rails.network.edge(self.cursor.edge)?.frame(self.cursor.station);
        let p = f.position.map(kn_units::Meters::value);
        Some(Track {
            point: DVec3::from(p),
            lateral: DVec3::from(f.lateral),
            up: DVec3::from(f.up),
            gauge: f.gauge.value(),
        })
    }

    /// The sides (signs) of the running rails broken by a crossing's gap under the wheelset: both in the middle of a diamond.
    pub(super) fn gap_sides(&self, rails: &Rails<'_>) -> impl Iterator<Item = f64> + use<> {
        let broken = [Side::Inner, Side::Outer].map(|side| {
            rails
                .network
                .crossings_at(self.cursor.edge, self.cursor.station)
                .any(|c| c.side == side)
                .then(|| sign(side))
        });
        broken.into_iter().flatten()
    }

    /// Whether the wheelset, at `shift` along the track's lateral, has its wheel on `side` (a sign) past the nose's
    /// gauge line.
    pub(super) fn past_nose(&self, table: &ContactTable, side: f64, shift: f64) -> bool {
        side * shift > flange_shift(table, side) - (self.back_to_back - BACK_TO_BACK) / 2.0
    }

    /// Sets the check rail's row for the coming step: of the check rails along the track here the one it is nearest to, on the back of its
    /// rail's wheel's flange, a wheel's rolling radius `radius` below the axle; idle with none. False where the world
    /// refused the row.
    pub(super) fn set_check(
        &self,
        world: &mut impl Burden,
        rails: &Rails<'_>,
        (centre, track): (DVec3, &Track),
        radius: f64,
    ) -> bool {
        let shift = (centre - track.point).dot(track.lateral);
        // The most the wheelset may shift away from a check rail's side, and what it has left of that.
        let left = |check: &CheckRail| {
            let most = check.gap_at(self.cursor.station).value() - (track.gauge - self.back_to_back) / 2.0;
            (most + sign(check.side) * shift, sign(check.side))
        };
        let checks = rails.network.checks_at(self.cursor.edge, self.cursor.station).map(left);
        let Some((gap, s)) = checks.min_by(|a, b| a.0.total_cmp(&b.0)) else {
            return world.set_external_row(self.check, IDLE_NORMAL);
        };
        let push = track.lateral * s;
        let back = track.lateral * (s * self.back_to_back / 2.0) - track.up * radius;
        let side = [RowSide::Body { body: self.axle.body, force: push, point: centre, moment: back.cross(push) }];
        world.set_external_row_sides(self.check, &side)
            && world.set_external_row(self.check, ExternalKind::Unilateral { gap })
    }
}
