//! One stroke of a tool's lip through the ground.
//!
//! Each step the lip sweeps a quad: its width by its travel. Every cell it overlaps adds up the share `dF` of its area
//! swept, up to all of it, times the depth `D` the lip then has under the ground as it stood before the pass. The cut
//! removes, all told, `∫ D dF` from the cell, in whole height units, so each step removes the new whole units of it and
//! nothing is lost to rounding or depends on the step size (`terrain.md` §4.2 A: "cut `f_area ×` the remaining depth each
//! step" leaves `e⁻¹` behind). A level lip takes `F D`; one that goes down or comes up on its way, a shovel's or a
//! bucket's as it digs in, takes what lay over its path.
//!
//! A cell the lip has left by more than another cell's width is forgotten: a lip that comes back over it is on another
//! pass and cuts what stands there then, at the depth it then has, and a stroke that runs for hours holds no more than
//! the cells about its lip.

use kn_units::Meters;

use super::clip::area_in_square;

/// A cell of the ground's grid.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct CellIndex {
    /// East.
    pub x: i64,
    /// South.
    pub z: i64,
}

/// How far a cell's centre may be from the lip and the cell still be of its pass, in cells: half a cell's diagonal, and
/// one more cell for a lip that trembles on a cell's edge.
const NEAR: f64 = 1.0 + core::f64::consts::FRAC_1_SQRT_2;

/// What the sum of a cell's swept parts may fall short of the whole by, in height units.
const ROUNDING: f64 = 1e-6;

/// One cell's part in the stroke.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Swept {
    /// The area swept, as a fraction of the cell, up to 1.
    fraction: f64,
    /// The mean depth over the whole cell of what lay over the lip's path, in height units.
    over: f64,
    /// The units removed so far.
    removed: i64,
}

/// What one step of a stroke did to a cell.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Passed {
    /// The cell.
    pub at: CellIndex,
    /// The height units of it to remove, none where the lip is over its bank.
    pub units: i64,
    /// How much of what the pass had not covered of it yet the step covered, 0 to 1.
    pub share: f64,
}

/// A tool lip's stroke through the ground: the cells it has touched, in cell order.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Stroke {
    cell: f64,
    touched: Vec<(CellIndex, Swept)>,
}

impl Stroke {
    /// A new stroke over a grid of cells `cell` wide.
    #[must_use]
    pub fn new(cell: Meters) -> Self {
        Self { cell: cell.value(), touched: Vec::new() }
    }

    /// Sweeps the lip from `from` (its two ends) to `to`, both as `[east, south]` in metres; `depth` gives how far
    /// the lip is under a cell's surface as it stands now, in height units. Returns each cell's units to remove this step,
    /// in cell order.
    pub fn sweep(
        &mut self,
        from: [[Meters; 2]; 2],
        to: [[Meters; 2]; 2],
        depth: impl Fn(CellIndex) -> i64,
    ) -> Vec<(CellIndex, i64)> {
        let passed = self.pass(from, to, depth);
        passed.into_iter().filter(|p| p.units > 0).map(|p| (p.at, p.units)).collect()
    }

    /// [`Self::sweep`], with every cell the lip newly covers some of and the share of it that is: what lies loose on it goes by
    /// that.
    pub fn pass(
        &mut self,
        from: [[Meters; 2]; 2],
        to: [[Meters; 2]; 2],
        depth: impl Fn(CellIndex) -> i64,
    ) -> Vec<Passed> {
        let m = |p: [Meters; 2]| [p[0].value(), p[1].value()];
        let quad = [m(from[0]), m(from[1]), m(to[1]), m(to[0])];
        let area = self.cell * self.cell;
        let (lo, hi) = bounds(&quad);
        let mut out = Vec::new();
        let span = |a: f64, b: f64| (cell_of(a / self.cell), cell_of(b / self.cell));
        let ((x0, x1), (z0, z1)) = (span(lo[0], hi[0]), span(lo[1], hi[1]));
        for z in z0..=z1 {
            for x in x0..=x1 {
                let at = CellIndex { x, z };
                let a = area_in_square(&quad, f64_of(x) * self.cell, f64_of(z) * self.cell, self.cell) / area;
                if a <= 0.0 {
                    continue;
                }
                let swept = match self.touched.binary_search_by_key(&at, |(k, _)| *k) {
                    Ok(i) => self.touched.get_mut(i).map(|(_, s)| s),
                    Err(i) => {
                        self.touched.insert(i, (at, Swept { fraction: 0.0, over: 0.0, removed: 0 }));
                        self.touched.get_mut(i).map(|(_, s)| s)
                    }
                };
                let Some(s) = swept else { continue };
                let (new, left) = (a.min(1.0 - s.fraction), depth(at));
                let share = if new > 0.0 { new / (1.0 - s.fraction) } else { 0.0 };
                s.fraction += new;
                s.over += new * f64_of((left + s.removed).max(0));
                let units = (whole(s.over + ROUNDING) - s.removed).min(left).max(0);
                s.removed += units;
                if units > 0 || share > 0.0 {
                    out.push(Passed { at, units, share });
                }
            }
        }
        out.sort_by_key(|p| p.at);
        let (a, b, near) = (m(to[0]), m(to[1]), NEAR * self.cell);
        let centre = |k: i64| (f64_of(k) + 0.5) * self.cell;
        self.touched.retain(|(at, _)| apart([centre(at.x), centre(at.z)], a, b) <= near);
        out
    }

    /// The height units this pass has taken from `at` so far: the bank stood that much higher there before it.
    #[must_use]
    pub fn removed(&self, at: CellIndex) -> i64 {
        self.touched
            .binary_search_by_key(&at, |(k, _)| *k)
            .ok()
            .and_then(|i| self.touched.get(i))
            .map_or(0, |(_, s)| s.removed)
    }
}

/// The distance from `p` to the segment from `a` to `b`.
fn apart(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let [along, off] = [[b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]];
    let long = along[0] * along[0] + along[1] * along[1];
    let t = if long > 0.0 { ((off[0] * along[0] + off[1] * along[1]) / long).clamp(0.0, 1.0) } else { 0.0 };
    libm::hypot(off[0] - t * along[0], off[1] - t * along[1])
}

fn bounds(poly: &[[f64; 2]; 4]) -> ([f64; 2], [f64; 2]) {
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    for p in poly {
        for k in 0..2 {
            let v = if k == 0 { p[0] } else { p[1] };
            if let (Some(l), Some(h)) = (lo.get_mut(k), hi.get_mut(k)) {
                *l = l.min(v);
                *h = h.max(v);
            }
        }
    }
    (lo, hi)
}

/// The floor of `v` as a cell number (bounded to ±2⁴⁰, far past any world).
fn cell_of(v: f64) -> i64 {
    whole(libm::floor(v.clamp(-1_099_511_627_776.0, 1_099_511_627_776.0)))
}

/// A whole `v` (|v| ≤ 2⁵²) as an `i64`, toward zero, by its bits.
fn whole(v: f64) -> i64 {
    let a = libm::trunc(v.abs()).min(4_503_599_627_370_496.0);
    let mut out = 0i64;
    let mut left = a;
    for bit in (0..52).rev() {
        let w = libm::ldexp(1.0, bit);
        if left >= w {
            left -= w;
            out |= 1 << bit;
        }
    }
    if v < 0.0 { -out } else { out }
}

/// `n` as an `f64`, exact for |n| < 2⁵³.
fn f64_of(n: i64) -> f64 {
    let hi = i32::try_from(n >> 26).unwrap_or(if n < 0 { i32::MIN } else { i32::MAX });
    let lo = i32::try_from(n & 0x3FF_FFFF).unwrap_or(0);
    f64::from(hi) * 67_108_864.0 + f64::from(lo)
}
