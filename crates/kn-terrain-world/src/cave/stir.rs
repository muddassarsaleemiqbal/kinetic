//! Which crests are to be looked at again, by what has changed since they last were.
//!
//! A crest stands or falls by its own soil and by the ground on the eight lines the pass marches from it. So a change is put down for the one cell it was
//! made in, and only when the pass comes are the crests found that can see it: those within the march on the same eight lines the other way. A wheel's rut has
//! the crests beside it looked at so, and not the four patches of a thousand cells each about it (`docs/decisions.md` §1470).

use super::around::{Bits, REACH, ROWS, along};
use crate::coord::{CellPos, PATCH_CELLS, PatchKey};
use crate::directory::Directory;
use crate::spread::least;
use rayon::prelude::*;

/// A patch's cells, a bit each, a word for each row.
pub(super) type Cells = [u32; ROWS];

/// What has been stirred in a patch.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Stir {
    /// The cells whose ground stands lower or higher now, or has other water on it.
    moved: Cells,
    /// The crests to look at because of what they themselves are made of.
    weaker: Cells,
}

impl Stir {
    /// `cell`'s ground has moved.
    pub(crate) fn move_at(&mut self, cell: CellPos) {
        set(&mut self.moved, cell);
    }

    /// The ground of each of the `cells` of the block whose first cell is `corner` has moved: a bit each, row by row.
    pub(crate) fn move_block(&mut self, corner: CellPos, cells: &[u64; 4]) {
        let [x, z] = [corner.x, corner.z].map(|n| n.rem_euclid(PATCH_CELLS));
        let rows =
            cells.iter().flat_map(|word| (0..4).map(move |n| u32::try_from(word >> (16 * n) & 0xffff).unwrap_or(0)));
        for (row, bits) in self.moved.iter_mut().skip(usize::try_from(z).unwrap_or(0)).zip(rows) {
            *row |= bits << x;
        }
    }

    /// `cell`'s soil holds by other strength than it did.
    pub(crate) fn weaken_at(&mut self, cell: CellPos) {
        set(&mut self.weaker, cell);
    }

    /// All of the patch is to be looked at.
    pub(crate) const fn weaken(&mut self) {
        self.weaker = [u32::MAX; ROWS];
    }

    /// Takes in what `other` holds of the same patch.
    pub(crate) fn join(&mut self, other: &Self) {
        merge(&mut self.moved, &other.moved);
        merge(&mut self.weaker, &other.weaker);
    }
}

/// Puts `cell` among `cells`.
fn set(cells: &mut Cells, cell: CellPos) {
    let [x, z] = [cell.x, cell.z].map(|n| n.rem_euclid(PATCH_CELLS));
    if let Some(row) = usize::try_from(z).ok().and_then(|z| cells.get_mut(z)) {
        *row |= 1 << x;
    }
}

/// Puts all of `from` into `into`.
fn merge(into: &mut Cells, from: &Cells) {
    for (a, b) in into.iter_mut().zip(from) {
        *a |= b;
    }
}

/// The crests to look at in each patch, in key order, by all that is `stirred`.
pub(super) fn crests(stirred: &Directory<PatchKey, Stir>) -> Vec<(PatchKey, Cells)> {
    let all: Vec<(PatchKey, &Stir)> = stirred.iter().collect();
    let mut looks: Vec<(PatchKey, Cells)> = all
        .par_iter()
        .with_min_len(least(all.len(), 2))
        .flat_map_iter(|&(key, stir)| {
            let (seen, (x, z)) = (seen(&stir.moved), key.coords());
            let round = (-1..=1).flat_map(|dz| (-1..=1).map(move |dx| (dx, dz)));
            let sees = round.map(move |(dx, dz)| (PatchKey::at(x + dx, z + dz), part(&seen, (dx, dz))));
            sees.chain([(key, stir.weaker)]).filter(|(_, cells)| *cells != [0; ROWS])
        })
        .collect();
    looks.sort_unstable_by_key(|look| look.0);
    // What a patch sees for each of those round it goes together.
    looks.dedup_by(|(key, cells), (last, all)| {
        let same = key == last;
        if same {
            merge(all, cells);
        }
        same
    });
    looks
}

/// The cells within the march of `moved` on the eight lines from each, themselves among them, in a square the march wider than the patch each way.
fn seen(moved: &Cells) -> Bits {
    let mut grid: Bits = [0; _];
    for (row, &cells) in grid.iter_mut().skip(REACH).zip(moved) {
        *row = u64::from(cells) << REACH;
    }
    let mut out = grid;
    for dir in [(1, 0), (0, 1), (1, 1), (-1, 1)] {
        for way in [dir, (-dir.0, -dir.1)] {
            for (row, seen) in out.iter_mut().zip(along(grid, way, &[1, 2, 4, 1])) {
                *row |= seen;
            }
        }
    }
    out
}

/// What of `seen` lies in the patch `(dx, dz)` from its own.
fn part(seen: &Bits, (dx, dz): (i64, i64)) -> Cells {
    core::array::from_fn(|row| {
        // The square's row and column that the other patch's first are, which for the ones before it lie outside.
        let first = |d: i64| i64::try_from(REACH).unwrap_or(0) + d * PATCH_CELLS;
        let at = usize::try_from(first(dz) + i64::try_from(row).unwrap_or(0)).ok();
        let bits = at.and_then(|at| seen.get(at)).copied().unwrap_or(0);
        let column = first(dx);
        let own = if column < 0 { bits << -column } else { bits >> column };
        u32::try_from(own & u64::from(u32::MAX)).unwrap_or(0)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cave::MARCH;
    use crate::coord::DIRS;

    /// The crests looked at for a cell that moved are the cell and the eight on each of the eight lines from it, whatever patches they lie in; for a cell that
    /// weakened, itself alone.
    #[test]
    fn a_change_is_seen_from_the_eight_lines_through_it() {
        for cell in [(0, 0), (13, 17), (31, 0), (-1, -32), (26, 5)].map(|(x, z)| CellPos::new(x, z)) {
            let mut stirred = Directory::new();
            stirred.get_or_insert_with(PatchKey::of(cell), Stir::default).unwrap().move_at(cell);
            let mut want = vec![cell];
            for d in DIRS {
                want.extend((1..=MARCH).map(|n| CellPos::new(cell.x + d.dx * n, cell.z + d.dz * n)));
            }
            let mut got = Vec::new();
            for (key, cells) in crests(&stirred) {
                let o = key.origin();
                for (z, row) in (0..).zip(cells) {
                    got.extend((0..32).filter(|x| row >> x & 1 == 1).map(|x| CellPos::new(o.x + x, o.z + z)));
                }
            }
            let place = |c: &CellPos| (c.z, c.x);
            want.sort_by_key(place);
            got.sort_by_key(place);
            assert_eq!(got, want);
            let mut weaker = Directory::new();
            weaker.get_or_insert_with(PatchKey::of(cell), Stir::default).unwrap().weaken_at(cell);
            assert_eq!(
                crests(&weaker).iter().map(|(_, c)| c.iter().map(|r| r.count_ones()).sum::<u32>()).sum::<u32>(),
                1
            );
        }
    }
}
