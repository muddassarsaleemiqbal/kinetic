//! The flux through every face between the cells of a [`super::sheet::Sheet`], second order in space: surface, depth and
//! velocity taken linear across a cell, by the smaller of the slopes to its two sides.
//!
//! A face belongs to the cell on its low side, so the window's own low sides belong to the empty cells before them. A row
//! of faces is those along x between its cells and those along z to the next row's.

use wide::f64x4;

use super::flow::{Flux, G, Side, minmod, through};
use super::sheet::{Block, Cells, Grid, Water, block, blocks, runs};
use super::wide::{LANES, back, chosen, onward, trunc};
use super::window::{Edge, Edges, NM};

/// The slopes of four cells' water along x and z, a cell's width.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Slopes {
    x: Water,
    z: Water,
}

/// What passes the far faces of four cells, along x and z.
#[derive(Clone, Copy, Debug)]
pub(super) struct Faces {
    pub(super) x: Flux,
    pub(super) z: Flux,
}

/// The whole nanometres that go through the far faces of four cells, along x and z.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Asks {
    pub(super) x: f64x4,
    pub(super) z: f64x4,
}

impl Block for Slopes {
    const NONE: &'static Self = &Self { x: *Water::NONE, z: *Water::NONE };
}

impl Block for Faces {
    const NONE: &'static Self = &Self { x: Flux::NONE, z: Flux::NONE };
}

impl Default for Faces {
    fn default() -> Self {
        *Self::NONE
    }
}

impl Block for Asks {
    const NONE: &'static Self = &Self { x: f64x4::ZERO, z: f64x4::ZERO };
}

/// The slopes of `k` between `a` before it and `c` after it, where all three run.
#[inline]
fn between(a: &Water, k: &Water, c: &Water, run: f64x4) -> Water {
    let run = run & runs(a.h) & runs(c.h);
    let lim = |a: f64x4, k: f64x4, c: f64x4| run & minmod(k - a, c - k);
    Water { h: lim(a.h, k.h, c.h), u: lim(a.u, k.u, c.u), v: lim(a.v, k.v, c.v), w: lim(a.w, k.w, c.w) }
}

/// Fills `out` with the slopes of the cells `on` of the second of three rows of water: none beside water that does not run,
/// where the bed's step says more than a slope would.
pub(super) fn slopes(out: &mut [Slopes], [before, here, after]: [&[Water]; 3], on: &[u64]) {
    for i in blocks(on) {
        let k = block(here, i);
        let run = runs(k.h);
        if !run.any() {
            if let Some(out) = out.get_mut(i) {
                *out = Slopes::default();
            }
            continue;
        }
        let (p, n) = (block(here, i - 1), block(here, i + 1));
        let west = Water { h: back(p.h, k.h), u: back(p.u, k.u), v: back(p.v, k.v), w: back(p.w, k.w) };
        let east = Water { h: onward(k.h, n.h), u: onward(k.u, n.u), v: onward(k.v, n.v), w: onward(k.w, n.w) };
        if let Some(out) = out.get_mut(i) {
            out.x = between(&west, k, &east, run);
            out.z = between(block(before, i), k, block(after, i), run);
        }
    }
}

/// A row of the sheet: its cells, their water and its slopes.
#[derive(Clone, Copy, Debug)]
pub(super) struct Row<'a> {
    pub(super) cells: &'a [Cells],
    pub(super) water: &'a [Water],
    pub(super) slopes: &'a [Slopes],
}

/// The water of `k`, its slopes `d` along an axis, `half` a cell on along it; its velocity as it is, along x and z.
#[inline]
fn side(k: &Water, d: &Water, half: f64) -> Side {
    let half = f64x4::splat(half);
    let h = (k.h + half * d.h).fast_max(f64x4::ZERO);
    Side { h, u: k.u + half * d.u, v: k.v + half * d.v, z: k.w + half * d.w - h }
}

impl Side {
    /// The same with its velocity through a face along z and along that face.
    #[inline]
    fn turned(self) -> Self {
        Self { u: self.v, v: self.u, ..self }
    }

    /// Each one cell on, `next` standing after them.
    #[inline]
    fn onward(self, next: Self) -> Self {
        Self {
            h: onward(self.h, next.h),
            u: onward(self.u, next.u),
            v: onward(self.v, next.v),
            z: onward(self.z, next.z),
        }
    }
}

/// What stands past the window's side beside cells whose own water there is `here`: a wall gives back what comes; open
/// ground goes on falling as it falls at the edge, by `fall` from the cell before, takes what runs off and gives nothing.
fn past(edge: Edge, up: bool, here: Side, fall: f64x4) -> Side {
    if edge == Edge::Wall {
        return Side { u: -here.u, ..here };
    }
    let none = f64x4::ZERO;
    let out = if up { here.u.fast_max(none) } else { here.u.fast_min(none) };
    Side { u: out, z: here.z + fall.fast_min(none), ..here }
}

/// The window's sides that a row of faces meets.
#[derive(Clone, Copy, Debug)]
pub(super) struct Ends {
    pub(super) edges: Edges,
    pub(super) grid: Grid,
    /// This row of cells, 0 being the empty one before the first.
    pub(super) r: usize,
}

/// The blocks whose far faces are to be found in a row whose cells are `here`, those of the row after it `next`: its own,
/// the one before them where the window's low side is a face of that, and before the window's first row the next one's.
fn blocks_of<'a>(r: usize, here: &'a [u64], next: &'a [u64]) -> impl Iterator<Item = usize> + 'a {
    let first = here.first().is_some_and(|w| w >> LANES & 1 == 1);
    first.then_some(0).into_iter().chain(blocks(if r == 0 { next } else { here }))
}

/// Fills `out` with the faces of row `ends.r`, the second of four, along x and to the row after it: the mean of them and
/// `first`'s, where there are some. The cells of its own that are in the sheet are `here`, those of the row after it `next`.
pub(super) fn faces(
    out: &mut [Faces],
    rows: &[Row<'_>; 4],
    (here, next): (&[u64], &[u64]),
    ends: Ends,
    first: Option<&[Faces]>,
) {
    let row = &rows[1];
    // The near sides of the block before last's cells, which the block before it wanted too.
    let mut ready: Option<(usize, Side)> = None;
    for i in blocks_of(ends.r, here, next) {
        let near = |i: usize| side(block(row.water, i), &block(row.slopes, i).x, -0.5);
        let mine = ready.filter(|(at, _)| *at == i).map_or_else(|| near(i), |(_, side)| side);
        let after = near(i + 1);
        ready = Some((i + 1, after));
        let new = Faces { x: along_x(row, i, mine.onward(after), ends), z: along_z(rows, i, ends) };
        if let Some(out) = out.get_mut(i) {
            *out = first.map_or(new, |first| {
                let first = block(first, i);
                Faces { x: first.x.mean(new.x), z: first.z.mean(new.z) }
            });
        }
    }
}

impl Ends {
    /// Which side of the window past cells along `axis` is, low and high.
    fn edge(&self, axis: usize) -> [Edge; 2] {
        self.edges.get(axis).copied().unwrap_or([Edge::Wall; 2])
    }

    /// The cells of block `i` whose far face is the window's low side along x, and its high side.
    #[inline]
    fn sides(&self, i: usize) -> [f64x4; 2] {
        let (last, lane) = self.grid.last();
        [chosen(if i == 0 { 8 } else { 0 }), chosen(if i == last { 1 << lane } else { 0 })]
    }

    /// Whether block `i` has a face on the window's sides along x.
    #[inline]
    fn meets(&self, i: usize) -> bool {
        i == 0 || i == self.grid.last().0
    }
}

/// The fluxes through the far faces of `row`'s block `i` along x, the water on their far sides `r`.
#[inline]
fn along_x(row: &Row<'_>, i: usize, mut r: Side, ends: Ends) -> Flux {
    let (cells, water, slopes) = (block(row.cells, i), block(row.water, i), &block(row.slopes, i).x);
    let next = (block(row.cells, i + 1), block(row.water, i + 1));
    let on_next = onward(cells.on, next.0.on);
    let (run, run_next) = (runs(water.h), runs(onward(water.h, next.1.h)));
    let mut open = cells.on & on_next & (run | run_next);
    let meets = ends.meets(i);
    let [low, high] = if meets { ends.sides(i) } else { [f64x4::ZERO; 2] };
    if meets {
        open |= (low & on_next & run_next) | (high & cells.on & run);
    }
    if !open.any() {
        return Flux::NONE;
    }
    let mut l = side(water, slopes, 0.5);
    if meets {
        let [edge_low, edge_high] = ends.edge(0);
        let beds = [block(row.cells, i.wrapping_sub(1)), cells, next.0, block(row.cells, i + 2)];
        let [ahead, two] = [onward(beds[1].bed, beds[2].bed), onward(beds[2].bed, beds[3].bed)];
        let (two_on, two) = (onward(on_next, onward(beds[2].on, beds[3].on)), onward(ahead, two));
        // Ground past the low side falls on by what it falls towards it.
        l = l.or(low, past(edge_low, false, r, two_on & (ahead - two)));
        let (behind_on, behind) = (back(beds[0].on, cells.on), back(beds[0].bed, cells.bed));
        r = r.or(high, past(edge_high, true, l, behind_on & (cells.bed - behind)));
    }
    kept(through(l, r), open, water, slopes)
}

/// The fluxes through the faces between block `i` of the second of `rows` and the third.
#[inline]
fn along_z(rows: &[Row<'_>; 4], i: usize, ends: Ends) -> Flux {
    let [before, here, next, after] = rows;
    let (cells, cells_next) = (block(here.cells, i), block(next.cells, i));
    let (water, water_next) = (block(here.water, i), block(next.water, i));
    let (run, run_next) = (cells.on & runs(water.h), cells_next.on & runs(water_next.h));
    let last = ends.r == ends.grid.size[1];
    let open = match (ends.r == 0, last) {
        (true, _) => run_next,
        (_, true) => run,
        _ => cells.on & cells_next.on & (run | run_next),
    };
    if !open.any() {
        return Flux::NONE;
    }
    let slopes = &block(here.slopes, i).z;
    let mut l = side(water, slopes, 0.5).turned();
    let mut r = side(water_next, &block(next.slopes, i).z, -0.5).turned();
    let [edge_low, edge_high] = ends.edge(1);
    if ends.r == 0 {
        let after = block(after.cells, i);
        l = past(edge_low, false, r, after.on & (cells_next.bed - after.bed));
    } else if last {
        let before = block(before.cells, i);
        r = past(edge_high, true, l, before.on & (cells.bed - before.bed));
    }
    kept(through(l, r), open, water, slopes)
}

/// `flux` where the face is `open`. Within a cell its bed's own slope drives its water: taken into its far face's side.
#[inline]
fn kept(flux: Flux, open: f64x4, k: &Water, d: &Water) -> Flux {
    let own = f64x4::splat(G) * k.h * (d.w - d.h);
    Flux { water: open & flux.water, along: open & flux.along, near: (open & flux.near) + own, far: open & flux.far }
}

/// Fills `out` with the whole nanometres that go through `faces`, of row `ends.r`, in `r` seconds a metre, without what
/// would come in over the window's sides.
pub(super) fn asks(out: &mut [Asks], faces: &[Faces], (here, next): (&[u64], &[u64]), ends: Ends, r: f64) {
    let none = f64x4::ZERO;
    let nm = |water: f64x4| trunc(water * f64x4::splat(r) * f64x4::splat(NM));
    for i in blocks_of(ends.r, here, next) {
        let faces = block(faces, i);
        let (mut x, mut z) = (nm(faces.x.water), nm(faces.z.water));
        if ends.meets(i) {
            let [low, high] = ends.sides(i);
            x = low.select(x.fast_min(none), high.select(x.fast_max(none), x));
        }
        if ends.r == 0 {
            z = z.fast_min(none);
        } else if ends.r == ends.grid.size[1] {
            z = z.fast_max(none);
        }
        if let Some(out) = out.get_mut(i) {
            *out = Asks { x, z };
        }
    }
}
