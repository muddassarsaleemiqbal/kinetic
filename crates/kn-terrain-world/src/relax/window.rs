//! A block's cells and the ring of cells around it, as surface heights: what one block's plan reads.

use std::sync::LazyLock;

use kn_terrain_soil::SoilKind;

use crate::coord::{BLOCK_CELLS, BlockKey, CellPos};
use crate::world::World;

/// Cells along a window's side: the block's 16 and one on each side.
const SIDE: i64 = BLOCK_CELLS + 2;
/// The same.
const ACROSS: usize = 18;
/// The block's own.
const INNER: usize = 16;
const _: () = assert!(ACROSS == INNER + 2 && SIDE == 18);

/// The loose soil's height on a cell, in 40 µm units: each kind's ticks over its loose density, since one unit of
/// soil at `ρ` kg/m³ weighs exactly `ρ` ticks (`terrain.md` §2.4).
#[inline]
pub(crate) fn loose_units(ticks: [u32; 8]) -> f64 {
    // A kind it has none of adds nothing: all of them without a branch, two at a time.
    let mut each = ticks.map(f64::from);
    each.iter_mut().zip(&*LOOSE).for_each(|(n, density)| *n /= density);
    each.into_iter().fold(0.0, |sum, n| sum + n)
}

/// Each kind's loose density, kg/m³, in [`SoilKind::ALL`]'s order.
pub(crate) static LOOSE: LazyLock<[f64; 8]> = LazyLock::new(|| SoilKind::ALL.map(|k| k.params().loose_density.value()));

/// Surface heights on a block and its ring.
pub(crate) struct Window {
    heights: Vec<f64>,
}

impl Window {
    /// The window around block `key`.
    pub(crate) fn around(world: &World, key: BlockKey) -> Self {
        let o = key.origin();
        Self { heights: world.tops(CellPos::new(o.x - 1, o.z - 1), [SIDE; 2]) }
    }

    /// The block's cells worth a look, a bit each, row by row: those of `moving` that stand over one of the eight round them by more than the first of
    /// `least`, and those at rest that do by more than the second, each along a row or a column and across them.
    pub(crate) fn steep(&self, moving: [u64; 4], [flows, starts]: [[f64; 2]; 2]) -> [u16; INNER] {
        let mut out = [0; INNER];
        let rows = self.heights.as_chunks::<ACROSS>().0;
        let moves = moving.iter().flat_map(|word| (0..4).map(move |n| word >> (16 * n) & 0xFFFF));
        for ((bits, moves), near) in out.iter_mut().zip(moves).zip(rows.windows(3)) {
            let [north, own, south] = near else { continue };
            // The lowest that each cell looks at, without a branch, so that it goes several cells at a time.
            let lowest = |toes: [(&[f64; ACROSS], usize); 4]| {
                let mut low = [f64::INFINITY; INNER];
                for (toes, skip) in toes {
                    for (low, &toe) in low.iter_mut().zip(toes.iter().skip(skip)) {
                        *low = if toe < *low { toe } else { *low };
                    }
                }
                low
            };
            let axial = lowest([(north, 1), (own, 0), (own, 2), (south, 1)]);
            let diagonal = lowest([(north, 0), (north, 2), (south, 0), (south, 2)]);
            let (mut flow, mut start) = ([0u64; INNER], [0u64; INNER]);
            for ((((flow, start), h), a), d) in
                flow.iter_mut().zip(&mut start).zip(own.iter().skip(1)).zip(&axial).zip(&diagonal)
            {
                let (a, d) = (h - a, h - d);
                *flow = u64::from(a > flows[0]) | u64::from(d > flows[1]);
                *start = u64::from(a > starts[0]) | u64::from(d > starts[1]);
            }
            let bits_of = |over: [u64; INNER]| (0..).zip(over).fold(0, |bits, (x, over)| bits | over << x);
            *bits = u16::try_from((bits_of(flow) & moves) | bits_of(start)).unwrap_or(u16::MAX);
        }
        out
    }

    /// The surface at the block's cell in column `x` and row `z`, and at the eight round it in [`crate::coord::DIRS`]' order.
    pub(crate) fn round(&self, x: usize, z: usize) -> Option<(f64, [f64; 8])> {
        let row = |down: usize| {
            let from = (z + down) * ACROSS + x;
            self.heights.get(from..from + 3).and_then(|three| <[f64; 3]>::try_from(three).ok())
        };
        let ([nw, n, ne], [w, own, e], [sw, s, se]) = (row(0)?, row(1)?, row(2)?);
        Some((own, [nw, n, ne, w, e, sw, s, se]))
    }
}
