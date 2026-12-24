//! A rectangle of ground under running water: what stands and moves on it, and what has left it.

use super::soil::{Erodible, KINDS, Moved};

/// Ticks a second (`air-water-hydro.md` §2.4 item 4), each in as many smaller steps as its fastest wave asks.
pub const TICK_RATE: u32 = 30;

/// The depth water stands at without running, nm: 1 mm, what clods and grains hold back (§2.4 item 2). It wets, soaks in
/// and dries; it does not flow.
pub const FILM: u32 = 1_000_000;

/// Nanometres in a metre.
pub(super) const NM: f64 = 1e9;

/// What lies past one side of the window.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Edge {
    /// A wall.
    #[default]
    Wall,
    /// Ground going on as it goes at the edge, taking what runs off.
    Open,
}

/// The window's sides: its low and its high side along x, then along z.
pub type Edges = [[Edge; 2]; 2];

/// Walls all round.
pub const WALLS: Edges = [[Edge::Wall; 2]; 2];
/// Open all round.
pub const OPEN: Edges = [[Edge::Open; 2]; 2];

/// The soil on top of a cell.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Top {
    /// Its kind, by the caller's index.
    pub kind: usize,
    /// How many ticks of it can be lifted this tick.
    pub ticks: u32,
    /// How readily it is cut beside its kind loose: the shares of its kind's `K_r` and `τ_c`.
    pub stands: [f64; 2],
}

impl Top {
    /// `ticks` of `kind` lying loose, as its kind's numbers were measured.
    #[must_use]
    pub const fn loose(kind: usize, ticks: u32) -> Self {
        Self { kind, ticks, stands: [1.0; 2] }
    }
}

/// The ground under the window, for one tick: each cell row by row, x first.
#[derive(Clone, Copy)]
pub struct Ground<'a> {
    /// Each cell's height, m.
    pub heights: &'a [f64],
    /// A cell's top soil; `None` for ground water does not cut. It is asked for only where the flow or the rain may loosen it,
    /// and how it stands counts only where the flow may, which comes with the cell.
    pub soils: &'a (dyn Fn(usize, bool) -> Option<Top> + Sync),
    /// Whether soil is loosened under water no deeper than the film too: where not, none is asked for but where water ran as
    /// the tick began.
    pub films: bool,
    /// The least shear that cuts any of it, however it stands, Pa: under slower water no cell's soil is asked for.
    pub least: f64,
    /// The kinds.
    pub kinds: &'a [Erodible; KINDS],
    /// Manning's roughness, s/m^(1/3).
    pub roughness: f64,
    /// The rain falling on each cell, as a depth of water a second, m/s; empty where none falls.
    pub rain: &'a [f64],
}

impl core::fmt::Debug for Ground<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Ground").field("roughness", &self.roughness).field("least", &self.least).finish_non_exhaustive()
    }
}

/// What has left the window over its open sides.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Left {
    /// Water, nm of depth on one cell.
    pub water: u64,
    /// Soil, ticks by kind.
    pub soil: [u64; KINDS],
}

/// A window's state, for a save.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RunoffSaved {
    size: [usize; 2],
    cell: f64,
    tick: f64,
    edges: Edges,
    water: Vec<(u32, u32)>,
    moving: Vec<(u32, [f64; 2])>,
    load: Vec<(u32, [u32; KINDS])>,
    owed: Vec<(u32, [f64; KINDS])>,
    short: Vec<(u32, [f64; KINDS])>,
    left: Left,
}

/// Running water over a rectangle of ground.
#[derive(Clone, Debug, PartialEq)]
pub struct Runoff {
    pub(super) size: [usize; 2],
    /// A cell's side, m, and what one of the caller's soil ticks weighs, kg.
    pub(super) cell: f64,
    pub(super) tick: f64,
    pub(super) edges: Edges,
    /// Each cell's water, nm.
    pub(super) water: Vec<u32>,
    /// Each cell's velocity along x and z, m/s.
    pub(super) moving: Vec<[f64; 2]>,
    /// The soil in each cell's water, ticks by kind.
    pub(super) load: Vec<[u32; KINDS]>,
    /// The part of a tick each cell's cutting (positive) and settling (negative) has yet to come to.
    pub(super) owed: Vec<[f64; KINDS]>,
    /// The part of a tick each cell's soil going out with its water has yet to come to.
    pub(super) short: Vec<[f64; KINDS]>,
    pub(super) left: Left,
    /// How much deeper each cell's water was set than it was, since the last tick, nm: rain the ground did not take in, or a
    /// stream let out there.
    pub(super) fed: Vec<u32>,
    /// Room its ticks work in.
    pub(super) sheet: super::sheet::Sheet,
}

impl Runoff {
    /// A dry window `size` cells along x and z of `cell` m a side, its soil counted in ticks of `tick` kg.
    #[must_use]
    pub fn new(size: [usize; 2], cell: f64, tick: f64, edges: Edges) -> Self {
        let n = size[0].saturating_mul(size[1]);
        Self {
            size,
            cell,
            tick,
            edges,
            water: vec![0; n],
            moving: vec![[0.0; 2]; n],
            load: vec![[0; KINDS]; n],
            owed: vec![[0.0; KINDS]; n],
            short: vec![[0.0; KINDS]; n],
            left: Left::default(),
            fed: vec![0; n],
            sheet: super::sheet::Sheet::default(),
        }
    }

    /// Its cells along x and along z.
    #[must_use]
    pub const fn size(&self) -> [usize; 2] {
        self.size
    }

    /// The water on cell `i`, nm.
    #[must_use]
    pub fn water(&self, i: usize) -> u32 {
        self.water.get(i).copied().unwrap_or(0)
    }

    /// Sets the water on cell `i`, nm: rain fallen on it, soaked or dried from it, pumped into it or out of it. What it
    /// has of the flow's speed it keeps.
    pub fn set_water(&mut self, i: usize, nm: u32) {
        if let Some(w) = self.water.get_mut(i) {
            if let Some(fed) = self.fed.get_mut(i) {
                *fed = fed.saturating_add(nm.saturating_sub(*w));
            }
            *w = nm;
        }
    }

    /// Sets the water on the cells of one row from cell `first` on, as [`Self::set_water`] does on one. Whether any of it runs
    /// or holds soil.
    pub fn set_row(&mut self, first: usize, nm: &[u32]) -> bool {
        let on = first..first.saturating_add(nm.len());
        if let (Some(water), Some(fed)) = (self.water.get_mut(on.clone()), self.fed.get_mut(on.clone()))
            && water != nm
        {
            for ((water, fed), &nm) in water.iter_mut().zip(fed).zip(nm) {
                *fed = fed.saturating_add(nm.saturating_sub(*water));
                *water = nm;
            }
        }
        let clear = self.sheet.muddy.get(first / self.size[0].max(1)).is_some_and(|muddy| !muddy);
        nm.iter().any(|&nm| nm > FILM)
            || !clear && self.load.get(on).is_some_and(|load| load.iter().flatten().fold(0, |all, &t| all | t) > 0)
    }

    /// The water on `many` cells of one row from cell `first` on, nm.
    #[must_use]
    pub fn row(&self, first: usize, many: usize) -> &[u32] {
        self.water.get(first..first.saturating_add(many)).unwrap_or_default()
    }

    /// Counts the water set since the last tick as having stood there: the window came over it.
    pub fn found(&mut self) {
        self.fed.fill(0);
    }

    /// The water's velocity on cell `i` along x and z, m/s.
    #[must_use]
    pub fn velocity(&self, i: usize) -> [f64; 2] {
        self.moving.get(i).copied().unwrap_or_default()
    }

    /// The soil in cell `i`'s water, ticks by kind.
    #[must_use]
    pub fn load(&self, i: usize) -> [u32; KINDS] {
        self.load.get(i).copied().unwrap_or_default()
    }

    /// What has left over the open sides so far.
    #[must_use]
    pub const fn left(&self) -> &Left {
        &self.left
    }

    /// All the water on it, nm of depth on one cell.
    #[must_use]
    pub fn volume(&self) -> u64 {
        self.water.iter().map(|&w| u64::from(w)).sum()
    }

    /// All the soil in its water, ticks by kind.
    #[must_use]
    pub fn carried(&self) -> [u64; KINDS] {
        let mut sum = [0; KINDS];
        for cell in &self.load {
            for (s, t) in sum.iter_mut().zip(cell) {
                *s += u64::from(*t);
            }
        }
        sum
    }

    /// Whether any water on it runs: stands over the film, or carries soil still to settle.
    #[must_use]
    pub fn runs(&self) -> bool {
        self.water.iter().any(|&w| w > FILM) || self.load.iter().flatten().any(|&t| t > 0)
    }

    /// The window moved `by` cells along x and z over the ground, what moves and hangs in the water going with the ground
    /// under it; and the soil in the water it leaves behind, by its old cells. The caller sets the water of every cell.
    #[must_use]
    pub fn moved(&self, by: [i64; 2]) -> (Self, Vec<Moved>) {
        let mut out = Self::new(self.size, self.cell, self.tick, self.edges);
        out.left = self.left;
        let mut behind = Vec::new();
        for (i, load) in self.load.iter().enumerate() {
            let to = self.after(i, by);
            if let Some(j) = to {
                put(&mut out.water, j, self.water(i));
                put(&mut out.moving, j, self.velocity(i));
                put(&mut out.load, j, *load);
                put(&mut out.owed, j, self.owed.get(i).copied().unwrap_or_default());
                put(&mut out.short, j, self.short.get(i).copied().unwrap_or_default());
            } else {
                let held = load.iter().enumerate().filter(|(_, t)| **t > 0);
                behind.extend(held.map(|(kind, &t)| Moved { cell: i, kind, ticks: i64::from(t) }));
            }
        }
        (out, behind)
    }

    /// Cell `i`'s place once the window has moved `by` cells.
    fn after(&self, i: usize, by: [i64; 2]) -> Option<usize> {
        let [nx, nz] = self.size;
        let to = |at: usize, by: i64, n: usize| {
            let at = usize::try_from(i64::try_from(at).ok()?.checked_sub(by)?).ok()?;
            (at < n).then_some(at)
        };
        let [dx, dz] = by;
        Some(to(i / nx.max(1), dz, nz)? * nx + to(i % nx.max(1), dx, nx)?)
    }

    /// Its state, the dry and still cells left out.
    #[must_use]
    pub fn save(&self) -> RunoffSaved {
        RunoffSaved {
            size: self.size,
            cell: self.cell,
            tick: self.tick,
            edges: self.edges,
            water: sparse(&self.water),
            moving: sparse(&self.moving),
            load: sparse(&self.load),
            owed: sparse(&self.owed),
            short: sparse(&self.short),
            left: self.left,
        }
    }

    /// The window [`Runoff::save`] kept. `None` for a save naming a cell it does not have.
    #[must_use]
    pub fn restore(saved: &RunoffSaved) -> Option<Self> {
        let mut out = Self::new(saved.size, saved.cell, saved.tick, saved.edges);
        dense(&saved.water, &mut out.water)?;
        dense(&saved.moving, &mut out.moving)?;
        dense(&saved.load, &mut out.load)?;
        dense(&saved.owed, &mut out.owed)?;
        dense(&saved.short, &mut out.short)?;
        out.left = saved.left;
        Some(out)
    }
}

#[cfg(test)]
impl RunoffSaved {
    /// The same save over a window of another size.
    pub(super) fn resized(self, size: [usize; 2]) -> Self {
        Self { size, ..self }
    }
}

/// Writes `v` at `i`, where there is one.
fn put<T>(all: &mut [T], i: usize, v: T) {
    if let Some(at) = all.get_mut(i) {
        *at = v;
    }
}

/// The entries that are not their default, with their places.
fn sparse<T: Copy + Default + PartialEq>(all: &[T]) -> Vec<(u32, T)> {
    (0u32..).zip(all).filter(|(_, v)| **v != T::default()).map(|(i, v)| (i, *v)).collect()
}

/// Writes `some` over their places in `all`.
fn dense<T: Copy>(some: &[(u32, T)], all: &mut [T]) -> Option<()> {
    for &(i, v) in some {
        *all.get_mut(usize::try_from(i).ok()?)? = v;
    }
    Some(())
}
