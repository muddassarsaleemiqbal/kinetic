//! Which way a mouldboard sends the soil it meets (`terrain.md` §4.2 B, "Spill and side-casting").
//!
//! The face pushes soil square to itself and drags it along by its friction, `tan δ` of that push at the most. Loose soil
//! creeps the way it is pushed, so it goes off the face's normal toward the blade's way by no more than `δ`: turned less than that
//! from square, a blade carries its soil along; turned more, the soil runs along the face to the trailing end and is cast off
//! there, at `ψ − δ` from the blade's way.
//!
//! The ground's cells are wider than a step's push, and a cell's soil moves whole. To the nearest cell, soil would follow
//! the grid's lines however the blade is turned; so what each move falls short along the edge, or goes too far, is
//! kept and made up by the next.

use kn_math::DVec3;
use kn_terrain_world::{CELL, CellPos};
use kn_units::Meters;

use crate::cutter::{centre, forward};

/// How near the face and how far from it the soil it shoves is put down, in cells.
const BAND: (f64, f64) = (0.25, 1.25);

/// A mouldboard over a step.
#[derive(Clone, Copy, Debug)]
pub(super) struct Face {
    pub(super) mid: DVec3,
    pub(super) ahead: DVec3,
    along: DVec3,
    /// How far it went square to itself, m, and how far along its own edge for each metre of that.
    pub(super) advance: f64,
    slides: f64,
}

impl Face {
    /// The face of the edge that went from `from` to `to`.
    pub(super) fn new(from: [DVec3; 2], to: [DVec3; 2]) -> Self {
        let (ahead, along) = (forward(to), (to[1] - to[0]).normalize_or_zero());
        let mid = (to[0] + to[1]) * 0.5;
        let went = mid - (from[0] + from[1]) * 0.5;
        let advance = went.dot(ahead);
        let slides = if advance > 0.0 { went.dot(along) / advance } else { 0.0 };
        Self { mid, ahead, along, advance, slides }
    }

    /// The cell just ahead of the face where `p` is along it.
    pub(super) fn front(&self, p: DVec3) -> CellPos {
        let q = self.mid + self.along * (p - self.mid).dot(self.along) + self.ahead * (0.75 * CELL.value());
        CellPos::under(Meters::new(q.x), Meters::new(q.z))
    }

    /// Where the soil on `cell` goes, dragged along by at most `drag` (`tan δ`); `owed` is how far along the edge the soil
    /// before it fell short of its way, m.
    pub(super) fn shoves(&self, cell: CellPos, drag: f64, owed: &mut f64) -> CellPos {
        let seen = |c: CellPos| {
            let p = centre(c) - self.mid;
            (p.dot(self.ahead), p.dot(self.along))
        };
        let (from, at) = seen(cell);
        let dragged = self.slides.clamp(-drag, drag);
        let near = self.front(centre(cell));
        let around = (-1..=1).flat_map(|z| (-1..=1).map(move |x| CellPos::new(near.x + x, near.z + z)));
        let size = CELL.value();
        let short = |c: CellPos| {
            let (s, t) = seen(c);
            (s, *owed + at + dragged * (s - from) - t)
        };
        let best = around
            .map(|c| (c, short(c)))
            .filter(|(_, (s, _))| (BAND.0 * size..BAND.1 * size).contains(s))
            .min_by(|(_, a), (_, b)| a.1.abs().total_cmp(&b.1.abs()));
        let (to, left) = best.map_or((near, 0.0), |(c, (_, left))| (c, left));
        *owed = left;
        to
    }
}
