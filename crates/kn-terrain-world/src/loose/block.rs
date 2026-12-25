//! One loose block: up to four kinds in a palette, or all eight where a fifth arrives.

use kn_terrain_soil::SoilKind;

use crate::relax::loose_units;

/// Cells in a block: 16 × 16.
pub const BLOCK_AREA: usize = 256;

/// How a block keeps its ticks.
#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum Store {
    /// Up to four kinds, each cell holding a tick count for each (16 bytes a cell).
    Palette { kinds: Vec<SoilKind>, ticks: Vec<[u32; 4]> },
    /// All eight kinds (32 bytes a cell), where a fifth kind arrived (rare).
    Full { ticks: Vec<[u32; 8]> },
}

/// Loose soil on 16 × 16 cells.
#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct LooseBlock {
    store: Store,
    /// The cells that were flowing after the last relaxation pass, one bit each: a flowing cell keeps flowing down to
    /// the stopping angle, a resting one starts only past the starting angle (`terrain.md` §4.3).
    moving: [u64; 4],
}

/// The soil of a block that holds four kinds at most, by those kinds, the lowest first, which is the order [`loose_units`] sums them in.
#[derive(Clone, Copy)]
pub(crate) struct Few<'a> {
    /// Each kind's index, its place in the palette and its loose density; past the last kind there is, a place that holds nothing.
    order: [(usize, usize, f64); 4],
    ticks: &'a [[u32; 4]],
}

impl Few<'_> {
    /// Which kinds they are, by index: past the last there is, one that is none.
    pub(crate) fn kinds(&self) -> [usize; 4] {
        self.order.map(|(kind, ..)| kind)
    }

    /// The kinds' loose densities, kg/m³.
    pub(crate) fn densities(&self) -> [f64; 4] {
        self.order.map(|(.., density)| density)
    }

    /// The ticks of each at cell `i`.
    #[inline]
    pub(crate) fn cell(&self, i: usize) -> [u32; 4] {
        let held = self.ticks.get(i).copied().unwrap_or([0; 4]);
        self.order.map(|(_, slot, _)| held.get(slot).copied().unwrap_or(0))
    }
}

/// How high a block's soil lies, to be asked for row by row.
pub(crate) struct Heights<'a> {
    block: &'a LooseBlock,
    few: Option<Few<'a>>,
}

impl<'a> Heights<'a> {
    pub(crate) fn of(block: &'a LooseBlock) -> Self {
        Self { block, few: block.few() }
    }

    /// Adds to each of `out` how high the soil lies ([`LooseBlock::units`]), cell by cell from `from` on.
    pub(crate) fn add_units(&self, from: usize, out: &mut [f64]) {
        let Some(few) = &self.few else {
            out.iter_mut().zip(from..).for_each(|(high, i)| *high += self.block.units(i));
            return;
        };
        for (high, held) in out.iter_mut().zip(few.ticks.get(from..).unwrap_or(&[])) {
            // Most ground is bare.
            if *held != [0; 4] {
                let units =
                    few.order.map(|(_, slot, density)| f64::from(held.get(slot).copied().unwrap_or(0)) / density);
                *high += units.into_iter().fold(0.0, |sum, n| sum + n);
            }
        }
    }
}

impl Default for LooseBlock {
    fn default() -> Self {
        Self::new()
    }
}

impl LooseBlock {
    /// An empty block.
    #[must_use]
    pub fn new() -> Self {
        Self { store: Store::Palette { kinds: Vec::new(), ticks: vec![[0; 4]; BLOCK_AREA] }, moving: [0; 4] }
    }

    /// No block at all, nothing kept for its cells: what stands in the place of one that is lent out.
    pub(crate) const fn hole() -> Self {
        Self { store: Store::Palette { kinds: Vec::new(), ticks: Vec::new() }, moving: [0; 4] }
    }

    /// The ticks of every kind at cell `i`, in [`SoilKind::ALL`]'s order.
    #[must_use]
    pub fn cell(&self, i: usize) -> [u32; 8] {
        let mut out = [0u32; 8];
        match &self.store {
            Store::Palette { kinds, ticks } => {
                if let Some(t) = ticks.get(i) {
                    for (k, &n) in kinds.iter().zip(t) {
                        if let Some(o) = out.get_mut(k.index()) {
                            *o = n;
                        }
                    }
                }
            }
            Store::Full { ticks } => {
                if let Some(t) = ticks.get(i) {
                    out = *t;
                }
            }
        }
        out
    }

    /// How high the soil at cell `i` lies, in 40 µm units ([`loose_units`]).
    pub(crate) fn units(&self, i: usize) -> f64 {
        if let Store::Palette { kinds, ticks } = &self.store
            && let Some(t) = ticks.get(i)
        {
            // Bare ground, or soil of one kind, as most is.
            let mut held = kinds.iter().zip(t).filter(|&(_, &n)| n > 0);
            match (held.next(), held.next()) {
                (None, _) => return 0.0,
                (Some((k, &n)), None) => return f64::from(n) / k.params().loose_density.value(),
                _ => {}
            }
        }
        loose_units(self.cell(i))
    }

    /// Its soil by the up to four kinds in its palette; `None` where it holds all eight.
    pub(crate) fn few(&self) -> Option<Few<'_>> {
        let Store::Palette { kinds, ticks } = &self.store else { return None };
        let mut order: [(usize, usize, f64); 4] = core::array::from_fn(|slot| {
            let kind = kinds.get(slot);
            (kind.map_or(usize::MAX, |k| k.index()), slot, kind.map_or(1.0, |k| k.params().loose_density.value()))
        });
        order.sort_unstable_by_key(|&(kind, slot, _)| (kind, slot));
        Some(Few { order, ticks })
    }

    /// Sets the ticks of every kind at cell `i`, moving to the eight-kind form where a fifth kind arrives.
    pub fn set_cell(&mut self, i: usize, value: [u32; 8]) {
        if let Store::Palette { kinds, ticks } = &mut self.store {
            // Mostly it holds no kind that the palette has not.
            let mut slots = [0; 4];
            for (slot, k) in slots.iter_mut().zip(kinds.iter()) {
                *slot = value.get(k.index()).copied().unwrap_or(0);
            }
            let met = |of: &[u32]| of.iter().map(|&n| usize::from(n > 0)).sum::<usize>();
            if met(&slots) == met(&value) {
                if let Some(t) = ticks.get_mut(i) {
                    *t = slots;
                }
                return;
            }
            let new = SoilKind::ALL.iter().zip(value).filter(|&(k, n)| n > 0 && !kinds.contains(k)).count();
            if kinds.len() + new > 4 {
                self.widen();
            }
        }
        match &mut self.store {
            Store::Palette { kinds, ticks } => {
                for (k, n) in SoilKind::ALL.iter().zip(value) {
                    if n > 0 && !kinds.contains(k) {
                        kinds.push(*k);
                    }
                }
                if let Some(t) = ticks.get_mut(i) {
                    for (slot, k) in t.iter_mut().zip(kinds.iter()) {
                        *slot = value.get(k.index()).copied().unwrap_or(0);
                    }
                }
            }
            Store::Full { ticks } => {
                if let Some(t) = ticks.get_mut(i) {
                    *t = value;
                }
            }
        }
    }

    /// Whether no cell holds any soil and none is flowing.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        let empty = match &self.store {
            Store::Palette { ticks, .. } => ticks.iter().all(|t| t.iter().all(|&n| n == 0)),
            Store::Full { ticks } => ticks.iter().all(|t| t.iter().all(|&n| n == 0)),
        };
        empty && self.moving == [0; 4]
    }

    /// Whether cell `i` was flowing after the last pass.
    #[must_use]
    pub fn moving(&self, i: usize) -> bool {
        self.moving.get(i / 64).is_some_and(|w| (w >> (i % 64)) & 1 == 1)
    }

    /// Which cells were flowing after the last pass, a bit each.
    #[must_use]
    pub const fn flowing(&self) -> [u64; 4] {
        self.moving
    }

    /// Marks the cells of `moving`, a bit each, as flowing and all others as resting.
    pub const fn set_flowing(&mut self, moving: [u64; 4]) {
        self.moving = moving;
    }

    /// Marks cell `i` as flowing or resting.
    pub fn set_moving(&mut self, i: usize, on: bool) {
        if let Some(w) = self.moving.get_mut(i / 64) {
            let bit = 1u64 << (i % 64);
            if on {
                *w |= bit;
            } else {
                *w &= !bit;
            }
        }
    }

    /// Whether it keeps all eight kinds (a fifth kind arrived).
    #[must_use]
    pub const fn is_wide(&self) -> bool {
        matches!(self.store, Store::Full { .. })
    }

    /// Moves to the eight-kind form.
    fn widen(&mut self) {
        let ticks = (0..BLOCK_AREA).map(|i| self.cell(i)).collect();
        self.store = Store::Full { ticks };
    }
}
