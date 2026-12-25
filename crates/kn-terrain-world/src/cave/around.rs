//! The ground a patch's crests look at when it is checked for faces that cave, and which of them have a face before them at all.

use crate::cave::pass::MARCH;
use crate::cave::stir::Cells;
use crate::coord::{CELL, CellPos, DIRS, PATCH_CELLS, PatchKey, UNIT};
use crate::world::World;

/// A patch's cells across with the march's reach on both sides.
const ACROSS: i64 = PATCH_CELLS + 2 * MARCH;

/// The same as a count, [`MARCH`] as one, and a patch's rows.
pub(super) const WIDE: usize = 48;
pub(super) const REACH: usize = 8;
pub(super) const ROWS: usize = 32;
const _: () = assert!(ACROSS == 48 && MARCH == 8 && PATCH_CELLS == 32);

/// A bit for each cell of a patch and its reach, row by row.
pub(super) type Bits = [u64; WIDE];

/// Every bit that lies on one of `bits` or up to as many steps of `(dx, dz)` short of it as `strides` come to together.
pub(super) fn along(mut bits: Bits, (dx, dz): (i64, i64), strides: &[usize]) -> Bits {
    // Each look reaches on from all those before it: 1, 2 and 4 are seven steps in three.
    for &step in strides {
        let last = bits;
        for (z, row) in bits.iter_mut().enumerate() {
            let from = match dz {
                0 => Some(z),
                d if d > 0 => Some(z + step),
                _ => z.checked_sub(step),
            };
            let there = from.and_then(|z| last.get(z)).copied().unwrap_or(0);
            *row |= match dx {
                0 => there,
                d if d > 0 => there >> step,
                _ => there << step,
            };
        }
    }
    bits
}

/// Where `here` stands over `there` by more than `least`, and where `there` over `here`: each cell's of `bits`. A height that is no number is no fall:
/// no crest that looks at one fails.
fn steeper(bits: &Bits, here: &[f64], there: &[f64], least: f64) -> (u64, u64) {
    let (mut from, mut to) = (0u64, 0u64);
    // Without a branch or a shift by a count, so that it goes several cells at a time.
    for ((a, b), &bit) in here.iter().zip(there).zip(bits) {
        let falls = a - b;
        from |= u64::from(falls > least).wrapping_neg() & bit;
        to |= u64::from(falls < -least).wrapping_neg() & bit;
    }
    (from, to)
}

/// The surfaces a patch's crests look at, in units: the patch's own and its neighbours' within the march, each read
/// once. Every crest looks at 64, so a patch read each cell 64 times over, and a wheel test's ruts spent half their
/// step looking the same cells up.
pub(super) struct Around {
    from: CellPos,
    /// No number where the solid is past any height.
    surfaces: Vec<f64>,
    lowest: f64,
    /// The first of the rows that are read, and how many: the others have no number.
    rows: (usize, usize),
}

impl Around {
    /// The ground the crests `looks` of patch `key` can see: what lies further than the march from all of them is not read.
    pub(super) fn new(world: &World, key: PatchKey, looks: &Cells) -> Self {
        let o = key.origin();
        let from = CellPos::new(o.x - MARCH, o.z - MARCH);
        let mut surfaces = vec![f64::NAN; WIDE * WIDE];
        let any = looks.iter().fold(0, |any, row| any | row);
        let (Some(north), Some(south)) = (looks.iter().position(|&r| r != 0), looks.iter().rposition(|&r| r != 0))
        else {
            return Self { from, surfaces, lowest: f64::INFINITY, rows: (0, 0) };
        };
        let (west, east) = (any.trailing_zeros(), 31 - any.leading_zeros());
        let (down, across) = (south - north + 1 + 2 * REACH, i64::from(east - west) + 1 + 2 * MARCH);
        let corner = CellPos::new(from.x + i64::from(west), from.z + i64::try_from(north).unwrap_or(0));
        let read = world.tops(corner, [across, i64::try_from(down).unwrap_or(0)]);
        let wide = usize::try_from(across).unwrap_or(0).max(1);
        let rows = surfaces.as_chunks_mut::<WIDE>().0.iter_mut().skip(north);
        for (row, tops) in rows.zip(read.chunks(wide)) {
            if let Some(row) = usize::try_from(west).ok().and_then(|west| row.get_mut(west..west + tops.len())) {
                row.copy_from_slice(tops);
            }
        }
        let lowest = read.iter().copied().fold(f64::INFINITY, f64::min);
        Self { from, surfaces, lowest, rows: (north, down) }
    }

    /// `cell`'s place in the lists.
    fn place(&self, cell: CellPos) -> Option<usize> {
        usize::try_from((cell.z - self.from.z) * ACROSS + (cell.x - self.from.x)).ok()
    }

    /// The surface at `cell`.
    pub(super) fn at(&self, cell: CellPos) -> Option<f64> {
        self.surfaces.get(self.place(cell)?).copied().filter(|s| !s.is_nan())
    }

    /// The patch's cells, a bit each in its rows, that may stand more than `least` over some cell within the march: all of an eighth of a patch square whose
    /// highest does over the lowest of the nine such squares round it.
    pub(super) fn high(&self, least: f64) -> Cells {
        const SIDE: usize = WIDE / REACH;
        let (mut highest, mut lowest) = ([[f64::NEG_INFINITY; SIDE]; SIDE], [[f64::INFINITY; SIDE]; SIDE]);
        for (z, row) in self.surfaces.as_chunks::<WIDE>().0.iter().enumerate() {
            let (Some(highest), Some(lowest)) = (highest.get_mut(z / REACH), lowest.get_mut(z / REACH)) else { break };
            for ((most, low), cells) in highest.iter_mut().zip(lowest).zip(row.as_chunks::<REACH>().0) {
                // A cell with no number is neither.
                *most = cells.iter().fold(*most, |most, &s| if s > most { s } else { most });
                *low = cells.iter().fold(*low, |low, &s| if s < low { s } else { low });
            }
        }
        let round = |z: usize, x: usize| {
            let rows = lowest.iter().skip(z.saturating_sub(1)).take(3);
            rows.flat_map(|row| row.iter().skip(x.saturating_sub(1)).take(3)).copied().fold(f64::INFINITY, f64::min)
        };
        let squares: [u32; ROWS / REACH] = core::array::from_fn(|z| {
            let row = highest.get(z + 1).into_iter().flat_map(|row| row.iter().skip(1).take(ROWS / REACH));
            let bits = row.zip((0..).step_by(REACH)).enumerate();
            bits.filter(|&(x, (&most, _))| most - round(z + 1, x + 1) > least)
                .fold(0, |all, (_, (_, at))| all | 0xffu32 << at)
        });
        core::array::from_fn(|z| squares.get(z / REACH).copied().unwrap_or(0))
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
            let (down, up) = (along(down, (dx, dz), &[1, 2, 4]), along(up, (-dx, -dz), &[1, 2, 4]));
            for ((row, down), up) in out.iter_mut().zip(down.iter().skip(REACH)).zip(up.iter().skip(REACH)) {
                *row |= down | up;
            }
        }
        out.map(|row| row >> MARCH & 0xffff_ffff)
    }

    /// Where the ground falls by more than `least` units from a cell to the one `(dx, dz)` from it, and where to the one the other way: a bit a
    /// cell, row by row.
    fn falls(&self, (dx, dz): (i64, i64), least: f64) -> (Bits, Bits) {
        let (mut down, mut up) = ([0; WIDE], [0; WIDE]);
        let rows = || self.surfaces.as_chunks::<WIDE>().0.iter();
        let below = usize::from(dz != 0);
        let bits = core::array::from_fn(|n| 1 << n);
        // The cell each bit stands for, in its own row and in the other's.
        let (skip, on) = (usize::from(dx < 0), usize::from(dx > 0));
        let bits_of = down.iter_mut().zip(up.iter_mut().skip(below));
        for ((here, there), (down, up)) in
            rows().zip(rows().skip(below)).zip(bits_of).skip(self.rows.0).take(self.rows.1)
        {
            let (from, to) = steeper(&bits, here.get(skip..).unwrap_or(&[]), there.get(on..).unwrap_or(&[]), least);
            *down = from << skip;
            *up = to << on;
        }
        (down, up)
    }

    /// Whether some toe that `cell`'s crest, `top` units high, looks at lies under it by more than `least` and more steeply than `gentle`: no other
    /// crest is worth a look at what it is made of.
    pub(super) fn stands_over(&self, cell: CellPos, top: f64, (gentle, least): (f64, f64)) -> bool {
        if top - self.lowest <= least {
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
                    Some(&s) if top - s <= least || s >= under => {}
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
