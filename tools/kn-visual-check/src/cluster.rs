//! Pixels that touch, gathered into patches.

use crate::fault::Area;

/// A patch of marked pixels: where, how many, and the strongest mark.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Patch {
    /// The box round it.
    pub area: Area,
    /// How many pixels are marked in it.
    pub pixels: usize,
    /// The strongest mark, levels.
    pub levels: u8,
}

/// The side of the cells marks are gathered in, pixels: marks a cell apart belong to one patch.
const CELL: usize = 8;

/// The patches of `marks`, a level for every pixel of a frame `size` large, 0 where nothing is marked.
#[must_use]
pub fn patches(marks: &[u8], size: (usize, usize)) -> Vec<Patch> {
    let (w, h) = size;
    let across = w.div_ceil(CELL).max(1);
    let mut cells: Vec<Option<Patch>> = vec![None; across * h.div_ceil(CELL)];
    for (i, &level) in marks.iter().enumerate().filter(|(_, l)| **l > 0) {
        let (x, y) = (i % w.max(1), i / w.max(1));
        let one = Patch { area: [x, y, x + 1, y + 1], pixels: 1, levels: level };
        if let Some(cell) = cells.get_mut(y / CELL * across + x / CELL) {
            *cell = Some(cell.map_or(one, |c| join(c, one)));
        }
    }
    let mut out = Vec::new();
    for start in 0..cells.len() {
        let Some(first) = cells.get_mut(start).and_then(Option::take) else { continue };
        let (mut patch, mut open) = (first, vec![start]);
        while let Some(at) = open.pop() {
            let (cx, cy) = (at % across, at / across);
            for ny in cy.saturating_sub(1)..=cy + 1 {
                for nx in cx.saturating_sub(1)..=(cx + 1).min(across - 1) {
                    let n = ny * across + nx;
                    if let Some(more) = cells.get_mut(n).and_then(Option::take) {
                        patch = join(patch, more);
                        open.push(n);
                    }
                }
            }
        }
        out.push(patch);
    }
    out
}

fn join(a: Patch, b: Patch) -> Patch {
    Patch { area: round(a.area, b.area), pixels: a.pixels + b.pixels, levels: a.levels.max(b.levels) }
}

/// The box round both.
#[must_use]
pub fn round([al, at, ar, ab]: Area, [bl, bt, br, bb]: Area) -> Area {
    [al.min(bl), at.min(bt), ar.max(br), ab.max(bb)]
}
