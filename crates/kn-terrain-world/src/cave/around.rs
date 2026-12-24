//! The ground a patch's crests look at when it is checked for faces that cave, and which of them have a face before them at all.

use crate::cave::pass::MARCH;
use crate::coord::{CELL, CellPos, DIRS, PATCH_CELLS, PatchKey, UNIT};
use crate::relax::SETTLE;
use crate::world::World;

/// A patch's cells across with the march's reach on both sides.
const ACROSS: i64 = PATCH_CELLS + 2 * MARCH;

/// A patch's rows.
const ROWS: usize = 32;

/// The solid heights and the surfaces a patch's crests look at, in units: the patch's own and its neighbours' within the march, each read
/// once. Every crest looks at 64, so a patch read each cell 64 times over, and a wheel test's ruts spent half their
/// step looking the same cells up.
pub(super) struct Around {
    from: CellPos,
    solids: Vec<i64>,
    /// No number where the solid is past any height.
    surfaces: Vec<f64>,
    lowest: f64,
}

impl Around {
    pub(super) fn new(world: &World, key: PatchKey) -> Self {
        let o = key.origin();
        let from = CellPos::new(o.x - MARCH, o.z - MARCH);
        let read = world.heights(from, [ACROSS, ACROSS]);
        let solids = read.iter().map(|r| r.0).collect();
        let surfaces: Vec<f64> =
            read.into_iter().map(|(solid, loose)| exact(solid).map_or(f64::NAN, |s| s + loose)).collect();
        let lowest = surfaces.iter().copied().fold(f64::INFINITY, f64::min);
        Self { from, solids, surfaces, lowest }
    }

    /// `cell`'s place in the lists.
    fn place(&self, cell: CellPos) -> Option<usize> {
        usize::try_from((cell.z - self.from.z) * ACROSS + (cell.x - self.from.x)).ok()
    }

    /// The solid height at `cell`.
    pub(super) fn solid(&self, cell: CellPos) -> Option<i64> {
        self.solids.get(self.place(cell)?).copied()
    }

    /// The surface at `cell`.
    pub(super) fn at(&self, cell: CellPos) -> Option<f64> {
        self.surfaces.get(self.place(cell)?).copied().filter(|s| !s.is_nan())
    }

    /// The patch's cells, a bit each in its rows from north to south, along some line from which the ground falls more steeply than `gentle` between two
    /// cells next to each other within the march. No other crest has a toe steeper than that under it, for a toe as far down as that is reached in
    /// steps one of which is as steep.
    pub(super) fn steep(&self, gentle: f64) -> [u64; ROWS] {
        let mut out = [0; ROWS];
        for (dx, dz) in [(1, 0), (0, 1), (1, 1), (-1, 1)] {
            let step = if dx != 0 && dz != 0 { core::f64::consts::SQRT_2 } else { 1.0 };
            // A millionth of a unit less than [`Self::stands_over`] goes by, which is more than its sums round off.
            let least = 0.999 * step * gentle * CELL.value() / UNIT.value() - 1e-6;
            let (down, up) = self.falls((dx, dz), least);
            for (n, row) in (MARCH..).zip(out.iter_mut()) {
                for j in 0..MARCH {
                    let at = |of: &[u64], z: i64| usize::try_from(z).ok().and_then(|z| of.get(z)).copied().unwrap_or(0);
                    let near = |bits: u64, along: i64| if along < 0 { bits << -along } else { bits >> along };
                    *row |= near(at(&down, n + j * dz), j * dx) | near(at(&up, n - j * dz), -j * dx);
                }
            }
        }
        out.map(|row| row >> MARCH & 0xffff_ffff)
    }

    /// Where the ground falls by more than `least` units from a cell to the one `(dx, dz)` from it, and where to the one the other way: a bit a
    /// cell, row by row.
    fn falls(&self, (dx, dz): (i64, i64), least: f64) -> (Vec<u64>, Vec<u64>) {
        let across = usize::try_from(ACROSS).unwrap_or(1);
        let rows: Vec<&[f64]> = self.surfaces.chunks_exact(across).collect();
        let (mut down, mut up) = (vec![0u64; rows.len()], vec![0u64; rows.len()]);
        let below = usize::try_from(dz).unwrap_or(0);
        for (z, (&here, &there)) in rows.iter().zip(rows.iter().skip(below)).enumerate() {
            // The cell each bit stands for, in its own row and in the other's.
            let (skip, on) = if dx < 0 { (1, 0) } else { (0, usize::try_from(dx).unwrap_or(0)) };
            let (mut from, mut to) = (0u64, 0u64);
            for (i, (a, b)) in here.iter().skip(skip).zip(there.iter().skip(on)).enumerate() {
                // A height that is no number is no fall: no crest that looks at one fails.
                from |= u64::from(a - b > least) << i;
                to |= u64::from(b - a > least) << i;
            }
            if let Some(row) = down.get_mut(z) {
                *row |= from << skip;
            }
            if let Some(row) = up.get_mut(z + below) {
                *row |= to << on;
            }
        }
        (down, up)
    }

    /// Whether some toe that `cell`'s crest, `top` units high, looks at lies under it by more than soil settles to and more steeply than `gentle`: no
    /// other crest is worth a look at what it is made of.
    pub(super) fn stands_over(&self, cell: CellPos, top: f64, gentle: f64) -> bool {
        if top - self.lowest <= SETTLE {
            return false;
        }
        let (Some(at), Some(across)) = (self.place(cell), usize::try_from(ACROSS).ok()) else { return true };
        DIRS.iter().any(|d| {
            let step = if d.diagonal { core::f64::consts::SQRT_2 } else { 1.0 };
            let low = top - if gentle > 0.0 { 0.999 * step * gentle * CELL.value() / UNIT.value() } else { 0.0 };
            // Each toe further out may lie as much lower again before it is steep.
            let fall = top - low;
            let next = |i: usize| match (d.dx, d.dz) {
                (x, z) if x < 0 && z < 0 => i.checked_sub(across + 1),
                (0, z) if z < 0 => i.checked_sub(across),
                (_, z) if z < 0 => i.checked_sub(across - 1),
                (x, 0) if x < 0 => i.checked_sub(1),
                (_, 0) => Some(i + 1),
                (x, _) if x < 0 => Some(i + across - 1),
                (0, _) => Some(i + across),
                _ => Some(i + across + 1),
            };
            let (mut i, mut under) = (at, top);
            for _ in 0..MARCH {
                let Some(toe) = next(i) else { return true };
                i = toe;
                under -= fall;
                match self.surfaces.get(i) {
                    Some(&s) if top - s <= SETTLE || s >= under => {}
                    _ => return true,
                }
            }
            false
        })
    }
}

/// A height in units as a float (exact: heights are far below 2⁵³ units).
pub(super) fn exact(units: i64) -> Option<f64> {
    i32::try_from(units).ok().map(f64::from)
}

#[cfg(test)]
mod tests;
