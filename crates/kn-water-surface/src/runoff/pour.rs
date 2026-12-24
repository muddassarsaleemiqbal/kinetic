//! The water moved through the faces in whole nanometres, and the soil in it in whole ticks. A cell asked for more than
//! it holds gives each face its share, rounded down, so what one cell loses the next gains to the unit. The part of a tick
//! of soil a pour is short of waits at its giver for the next: a film gives a thousandth of its water at a time, and with
//! each share rounded down on its own a sixth of its soil stayed behind.

use rayon::prelude::*;
use wide::f64x4;

use super::band::{Band, Moves, Rings};
use super::faces::Asks;
use super::push::{Round, Step, gives};
use super::sheet::{Cells, Sheet, block, blocks, row};
use super::soil::KINDS;
use super::wide::{LANES, whole};
use super::window::Runoff;

/// The rows of a band: enough that the few worked out twice are a small part of them.
const BAND: usize = 40;

/// A cell's soil going out with its water: the cell, the ticks to those before it along x and z and after it along x and z,
/// and the parts of a tick it is then short of.
#[derive(Clone, Copy, Debug)]
pub(super) struct Sent {
    cell: usize,
    out: [[u32; KINDS]; 4],
    short: [f64; KINDS],
}

/// The soil in the window's water, ticks by kind, and the parts of a tick each cell's is short of, `nx` cells to a row.
#[derive(Clone, Copy, Debug)]
pub(super) struct Laden<'a> {
    load: &'a [[u32; KINDS]],
    short: &'a [[f64; KINDS]],
    nx: usize,
}

impl Laden<'_> {
    /// Adds to `sent` the soil that goes with the water `asks` takes out of row `r`'s `cells`, those `on`, in the same share.
    pub(super) fn sends(
        &self,
        asks: &Round<'_, Asks>,
        (cells, on): (&[Cells], &[u64]),
        r: usize,
        sent: &mut Vec<Sent>,
    ) {
        let z = r - 1;
        let (load, short) = (row(self.load, z, self.nx), row(self.short, z, self.nx));
        for i in blocks(on) {
            let from = (i - 1) * LANES;
            let four = load.get(from..(from + LANES).min(self.nx)).unwrap_or_default();
            if four.iter().flatten().fold(0, |all, &t| all | t) == 0 {
                continue;
            }
            let (gives, has) = (gives(asks, i).map(f64x4::to_array), block(cells, i).nm.to_array());
            for ((k, load), has) in four.iter().enumerate().zip(has) {
                if load.iter().all(|&t| t == 0) {
                    continue;
                }
                let x = from + k;
                // The faces in turn: a part of a tick left at one goes with the next. The window's low sides come last.
                let turns = match (x == 0, z == 0) {
                    (false, false) => [1, 0, 2, 3],
                    (true, false) => [1, 2, 3, 0],
                    (false, true) => [0, 2, 3, 1],
                    (true, true) => [2, 3, 0, 1],
                };
                let faces = gives.map(|four| four.get(k).copied().unwrap_or(0.0));
                let short = short.get(x).copied().unwrap_or_default();
                sent.extend(share((z * self.nx + x, load, short), (faces, has), turns));
            }
        }
    }
}

impl Runoff {
    /// One `step` of the water over `sheet`: through the faces where it stands and where that would leave it, and by the mean
    /// of the two for good, its soil with it. Each band of rows works in its own of `rings`.
    pub(super) fn pour(&mut self, sheet: &Sheet, rings: &mut Vec<Rings>, step: Step) {
        let nx = self.size[0].max(1);
        rings.resize_with(self.size[1].div_ceil(BAND), || Rings::new(sheet.grid.wide));
        let laden = Laden { load: &self.load, short: &self.short, nx };
        let band = Band { sheet, edges: self.edges, step, laden };
        let rows = self.water.par_chunks_mut(BAND * nx).zip(self.moving.par_chunks_mut(BAND * nx)).zip(rings);
        let least = if sheet.many { 1 } else { usize::MAX };
        let one = |(i, ((water, moving), rings))| band.run(rings, i * BAND + 1, water, moving);
        let all: Vec<Moves> = rows.enumerate().with_min_len(least).map(one).collect();
        for moves in all {
            self.left.water += moves.lost;
            self.carry(&moves.sent);
        }
    }

    /// Moves what is `sent` from cell to cell, or out of the window.
    fn carry(&mut self, sent: &[Sent]) {
        let [nx, nz] = self.size;
        for s in sent {
            if let (Some(load), Some(short)) = (self.load.get_mut(s.cell), self.short.get_mut(s.cell)) {
                for out in &s.out {
                    load.iter_mut().zip(out).for_each(|(t, o)| *t = t.saturating_sub(*o));
                }
                *short = s.short;
            }
        }
        for s in sent {
            let (x, z) = (s.cell % nx.max(1), s.cell / nx.max(1));
            let to = [
                (x > 0).then(|| s.cell - 1),
                (z > 0).then(|| s.cell - nx),
                (x + 1 < nx).then_some(s.cell + 1),
                (z + 1 < nz).then_some(s.cell + nx),
            ];
            for (out, to) in s.out.iter().zip(to) {
                if let Some(load) = to.and_then(|to| self.load.get_mut(to)) {
                    load.iter_mut().zip(out).for_each(|(t, o)| *t = t.saturating_add(*o));
                } else {
                    self.left.soil.iter_mut().zip(out).for_each(|(t, o)| *t += u64::from(*o));
                }
            }
        }
    }
}

/// What of a cell's `load` goes out through its `faces`, nm each, of the water it `has`, in `turns`; none where none runs out.
fn share(
    (cell, load, mut short): (usize, &[u32; KINDS], [f64; KINDS]),
    (faces, has): ([f64; 4], f64),
    turns: [usize; 4],
) -> Option<Sent> {
    let mut out = [[0; KINDS]; 4];
    let mut left = *load;
    let mut any = false;
    for turn in turns {
        let (Some(&nm), Some(out)) = (faces.get(turn), out.get_mut(turn)) else { continue };
        if nm <= 0.0 {
            continue;
        }
        any = true;
        let share = nm / has.max(1.0);
        for (((out, left), short), t) in out.iter_mut().zip(&mut left).zip(&mut short).zip(load) {
            let due = *short + f64::from(*t) * share;
            // `due` is no less than none: its whole part by the bits.
            let down = u32::try_from(whole(libm::floor(due))).unwrap_or(u32::MAX);
            *out = down.min(*left);
            *left -= *out;
            *short = (due - f64::from(*out)).min(1.0);
        }
    }
    any.then_some(Sent { cell, out, short })
}
