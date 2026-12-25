//! The running water as the flow equations see it: which cells it runs on and those beside them, and their depths,
//! velocities and beds, in rows of blocks of four cells.
//!
//! The rows go one past the window on its two sides along z, and one block past it along x, and nothing stands there, so a
//! cell at the window's side has cells beside it as any other has.

use core::ops::Range;

use rayon::prelude::*;
use wide::f64x4;

use super::band::Rings;
use super::flow::G;
use super::ring::clear;
use super::wide::{LANES, chosen};
use super::window::{FILM, NM, Runoff};

/// The film's depth, m: water no deeper does not run.
pub(super) const THIN: f64 = 1e-3;
/// Fewer cells than this are done sooner by one thread than handed round.
const FEW: u32 = 4_000;

/// The water on four cells: its depth, m, its velocity along x and z, m/s, and its surface, m; or the slopes of those.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Water {
    pub(super) h: f64x4,
    pub(super) u: f64x4,
    pub(super) v: f64x4,
    pub(super) w: f64x4,
}

/// Four cells: their beds, m, their counts of water, nm, and which of them are in the sheet.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Cells {
    pub(super) bed: f64x4,
    pub(super) nm: f64x4,
    pub(super) on: f64x4,
}

/// Which of a row's cells are in the sheet, their water, and themselves.
type Lines<'a> = (&'a mut [u64], (&'a mut [Water], &'a mut [Cells]));

/// How the rows lie.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) struct Grid {
    /// The window's cells along x and z.
    pub(super) size: [usize; 2],
    /// The blocks of a row, and the words of 64 bits that say which of its cells are in the sheet.
    pub(super) wide: usize,
    pub(super) words: usize,
}

impl Grid {
    /// The rows over a window of `size`.
    fn over(size: [usize; 2]) -> Self {
        let wide = size[0].div_ceil(LANES) + 2;
        Self { size, wide, words: (wide * LANES).div_ceil(64) }
    }

    /// The rows with the two that nothing stands on.
    const fn rows(&self) -> usize {
        self.size[1] + 2
    }

    /// The block of the window's last cell along x, and which of it the cell is.
    pub(super) const fn last(&self) -> (usize, usize) {
        let last = self.size[0] + LANES - 1;
        (last / LANES, last % LANES)
    }
}

/// Row `r` of `of` entries out of `all`; an empty one past its end.
pub(super) fn row<T>(all: &[T], r: usize, of: usize) -> &[T] {
    let from = r.saturating_mul(of);
    all.get(from..from.saturating_add(of)).unwrap_or_default()
}

/// Four cells' numbers of some kind.
pub(super) trait Block: Copy + 'static {
    /// Where there are none.
    const NONE: &'static Self;
}

impl Block for f64x4 {
    const NONE: &'static Self = &Self::ZERO;
}

impl Block for Water {
    const NONE: &'static Self = &Self { h: f64x4::ZERO, u: f64x4::ZERO, v: f64x4::ZERO, w: f64x4::ZERO };
}

impl Block for Cells {
    const NONE: &'static Self = &Self { bed: f64x4::ZERO, nm: f64x4::ZERO, on: f64x4::ZERO };
}

/// Block `i` of a `row`; nought past its end.
#[inline]
pub(super) fn block<T: Block>(row: &[T], i: usize) -> &T {
    row.get(i).unwrap_or(T::NONE)
}

/// The blocks that have any of a row's cells, a bit each in `words`, in them.
#[inline]
pub(super) fn blocks(words: &[u64]) -> impl Iterator<Item = usize> {
    words.iter().enumerate().flat_map(|(i, &word)| {
        let mut left = word;
        core::iter::from_fn(move || {
            let at = usize::try_from(left.trailing_zeros()).ok().filter(|_| left != 0)? / LANES;
            left &= !(15 << (at * LANES));
            Some(i * 64 / LANES + at)
        })
    })
}

/// What a step works from. It keeps nothing from one step to the next but its room.
#[derive(Debug, Default)]
pub(super) struct Sheet {
    pub(super) grid: Grid,
    /// Which cells water runs on or beside, a bit each, and which it runs on.
    on: Vec<u64>,
    pub(super) wet: Vec<u64>,
    /// The cells' water, and the cells.
    water: Vec<Water>,
    cells: Vec<Cells>,
    /// Whether there are cells enough for more than one thread.
    pub(super) many: bool,
    /// The fastest anything goes in each row, m/s, as [`Sheet::take`] says.
    fast: Vec<f64>,
    /// Whether any soil hangs in the water of each of the window's rows since the last tick; empty where that is not known.
    pub(super) muddy: Vec<bool>,
    /// What each band of rows works in.
    pub(super) rings: Vec<Rings>,
}

/// Room to work in is nothing a run of water has: two with other room are the same.
impl PartialEq for Sheet {
    fn eq(&self, _: &Self) -> bool {
        true
    }
}

impl Clone for Sheet {
    fn clone(&self) -> Self {
        Self::default()
    }
}

/// Word `i` of a row's `words` moved on by one entry, and back by one.
fn beside(words: &[u64], i: usize) -> u64 {
    let word = |i: Option<usize>| i.and_then(|i| words.get(i)).copied().unwrap_or(0);
    let here = word(Some(i));
    here << 1 | word(i.checked_sub(1)) >> 63 | here >> 1 | word(Some(i + 1)) << 63
}

impl Sheet {
    /// Room for a window of `size`, all of it empty.
    fn room(size: [usize; 2]) -> Self {
        let grid = Grid::over(size);
        let words = vec![0; grid.words * grid.rows()];
        let all = grid.wide * grid.rows();
        let (water, cells) = (vec![Water::default(); all], vec![Cells::default(); all]);
        let fast = vec![0.0; grid.rows()];
        let (muddy, rings) = (Vec::new(), Vec::new());
        Self { grid, on: words.clone(), wet: words, water, cells, many: false, fast, muddy, rings }
    }

    /// The water of row `r`; none past the last.
    #[inline]
    pub(super) fn water(&self, r: usize) -> &[Water] {
        row(&self.water, r, self.grid.wide)
    }

    /// The cells of row `r`; none past the last.
    #[inline]
    pub(super) fn row(&self, r: usize) -> &[Cells] {
        row(&self.cells, r, self.grid.wide)
    }

    /// Which of row `r`'s cells are in the sheet, a bit each.
    #[inline]
    pub(super) fn on(&self, r: usize) -> &[u64] {
        row(&self.on, r, self.grid.words)
    }

    /// Takes up the cells of `run` whose water runs, with those beside them, over ground at `heights`; and the fastest that
    /// anything goes there, m/s, twice a wave's own speed with the water's. None where no water runs.
    pub(super) fn load(&mut self, run: &Runoff, heights: &[f64]) -> Option<f64> {
        if self.grid.size != run.size || self.on.is_empty() {
            *self = Self::room(run.size);
        }
        self.take(run, heights, 1..self.grid.size[1] + 1)
    }

    /// [`Sheet::load`] of `rows` alone, the others left as they are.
    pub(super) fn take(&mut self, run: &Runoff, heights: &[f64], rows: Range<usize>) -> Option<f64> {
        self.find(&run.water, rows.start.saturating_sub(1)..rows.end + 1);
        let running = self.running(rows.clone());
        self.many = running >= FEW;
        let (Grid { wide, words, size: [nx, _] }, wet) = (self.grid, &self.wet);
        // No cell past the window's sides is one of them.
        let inside: Vec<u64> = (0..words)
            .map(|i| (0..64).filter(|b| (LANES..LANES + nx).contains(&(i * 64 + b))).fold(0, |all, b| all | 1 << b))
            .collect();
        let one = |(k, (on, (flow, cells))): (usize, Lines<'_>)| {
            let z = rows.start + k - 1;
            let were: Vec<u64> = on.to_vec();
            let (before, here, after) = (row(wet, z, words), row(wet, z + 1, words), row(wet, z + 2, words));
            let all = on.iter_mut().zip(&inside).zip(before).zip(here).zip(after).enumerate();
            for (i, ((((on, inside), a), b), c)) in all {
                *on = (a | b | c | beside(here, i)) & inside;
            }
            clear(flow, &were, on);
            clear(cells, &were, on);
            take_up((flow, cells), on, (row(&run.water, z, nx), row(&run.moving, z, nx), row(heights, z, nx)))
        };
        let blocks = self.water.par_chunks_mut(wide.max(1)).zip(self.cells.par_chunks_mut(wide.max(1)));
        let lines = self.on.par_chunks_mut(words.max(1)).zip(blocks).zip(&mut self.fast);
        let least = if self.many { 1 } else { usize::MAX };
        let each = lines.skip(rows.start).take(rows.len()).enumerate().with_min_len(least);
        let fastest = each.map(|(k, (lines, fast))| {
            *fast = one((k, lines));
            *fast
        });
        let fastest = fastest.reduce(|| 0.0, f64::max);
        (running > 0).then_some(fastest)
    }

    /// How many cells of `rows` water runs on.
    pub(super) fn running(&self, rows: Range<usize>) -> u32 {
        let words = self.grid.words;
        self.wet.iter().skip(rows.start * words).take(rows.len() * words).map(|w| w.count_ones()).sum()
    }

    /// The fastest anything goes in row `r`, m/s.
    pub(super) fn fast(&self, r: usize) -> f64 {
        self.fast.get(r).copied().unwrap_or(0.0)
    }

    /// Changes the water of row `r`, block by block.
    pub(super) fn alter(&mut self, r: usize, how: impl Fn(usize, &Cells, Water) -> Water) {
        let Grid { wide, words, .. } = self.grid;
        let (on, cells) = (row(&self.on, r, words), row(&self.cells, r, wide));
        let water = self.water.get_mut(r * wide..(r + 1) * wide).unwrap_or_default();
        for i in blocks(on) {
            if let Some(water) = water.get_mut(i) {
                *water = how(i, block(cells, i), *water);
            }
        }
    }

    /// Finds which cells of `rows` `water` runs on.
    fn find(&mut self, water: &[u32], rows: Range<usize>) {
        let (words, [nx, nz]) = (self.grid.words.max(1), self.grid.size);
        let rows = rows.start.max(1)..rows.end.min(nz + 1);
        let one = |(k, wet): (usize, &mut [u64])| {
            let water = row(water, rows.start + k - 1, nx);
            // A row's first word holds four cells fewer, those before the window's first.
            let (first, rest) = water.split_at_checked(64 - LANES).unwrap_or((water, &[]));
            let bits = |cells: &[u32]| cells.iter().rev().fold(0, |all, &nm| all << 1 | u64::from(nm > FILM));
            let all = core::iter::once(bits(first) << LANES).chain(rest.chunks(64).map(bits));
            wet.iter_mut().zip(all).for_each(|(to, bits)| *to = bits);
        };
        self.wet.par_chunks_mut(words).skip(rows.start).take(rows.len()).enumerate().with_min_len(64).for_each(one);
    }

    /// The longest step a flow whose [`Sheet::load`] is `fastest` allows, s, over cells `cell` m wide.
    pub(super) fn stride(fastest: f64, cell: f64, courant: f64) -> f64 {
        courant * cell / fastest.max(1e-9)
    }
}

/// Fills a row's `flow` and `cells` with those that are `on` of its `water`, `moving` and `heights`; the fastest anything goes
/// there.
fn take_up(
    (flow, cells): (&mut [Water], &mut [Cells]),
    on: &[u64],
    (water, moving, heights): (&[u32], &[[f64; 2]], &[f64]),
) -> f64 {
    let mut fastest = f64x4::ZERO;
    for i in blocks(on) {
        let bed = f64x4::new(four(heights, (i - 1) * LANES));
        let (Water { h, u, v, w }, nm) = stands((water, moving), i, bed);
        let on = chosen(on.get(i * LANES / 64).copied().unwrap_or(0) >> (i * LANES % 64));
        if let (Some(flow), Some(cells)) = (flow.get_mut(i), cells.get_mut(i)) {
            *flow = Water { h, u, v, w };
            *cells = Cells { bed, nm, on };
        }
        let wave = f64x4::splat(2.0) * (f64x4::splat(G) * h).sqrt();
        fastest = fastest.fast_max(on & (u.abs() + v.abs() + wave));
    }
    fastest.to_array().into_iter().fold(0.0, f64::max)
}

/// The water on block `i` of a row, of its counts and velocities, over its `bed`; and its counts.
pub(super) fn stands((water, moving): (&[u32], &[[f64; 2]]), i: usize, bed: f64x4) -> (Water, f64x4) {
    let from = (i - 1) * LANES;
    let nm = f64x4::new(four(water, from).map(f64::from));
    let [a, b, c, d] = four(moving, from);
    let (u, v) = (f64x4::new([a[0], b[0], c[0], d[0]]), f64x4::new([a[1], b[1], c[1], d[1]]));
    let h = nm / f64x4::splat(NM);
    (Water { h, u, v, w: h + bed }, nm)
}

/// The four entries of `row` from `at` on, none past its end.
#[inline]
fn four<T: Copy + Default>(row: &[T], at: usize) -> [T; LANES] {
    let four = row.get(at..).and_then(|r| r.first_chunk::<LANES>()).copied();
    four.unwrap_or_else(|| core::array::from_fn(|k| row.get(at + k).copied().unwrap_or_default()))
}

/// Whether each of four depths is water that runs.
#[inline]
pub(super) fn runs(h: f64x4) -> f64x4 {
    h.simd_gt(f64x4::splat(THIN))
}
