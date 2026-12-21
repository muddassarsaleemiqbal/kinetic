//! One stroke of a tool's lip through the ground.
//!
//! Each step the lip sweeps a quad: its width by its travel. Every cell it overlaps records the depth of the cut at
//! its first contact, `D₀`, and the fraction of its area swept so far, `F`. The cut removes, all told, `F D₀` from
//! the cell, in whole height units, so each step removes the new whole units of `F D₀` and nothing is lost to
//! rounding or depends on the step size (`terrain.md` §4.2 A: "cut `f_area ×` the remaining depth each step" leaves
//! `e⁻¹` behind).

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

/// One cell's part in the stroke.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Swept {
    /// The area swept, as a fraction of the cell, up to 1.
    fraction: f64,
    /// The depth of the cut at first contact, in height units.
    depth: i64,
    /// The units removed so far.
    removed: i64,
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

    /// Sweeps the lip from `from` (its two ends) to `to`, both as `[east, south]` in metres; `depth` gives a newly
    /// touched cell's cut depth at first contact, in height units. Returns each cell's units to remove this step,
    /// in cell order.
    pub fn sweep(
        &mut self,
        from: [[Meters; 2]; 2],
        to: [[Meters; 2]; 2],
        depth: impl Fn(CellIndex) -> i64,
    ) -> Vec<(CellIndex, i64)> {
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
                        self.touched.insert(i, (at, Swept { fraction: 0.0, depth: depth(at).max(0), removed: 0 }));
                        self.touched.get_mut(i).map(|(_, s)| s)
                    }
                };
                let Some(s) = swept else { continue };
                s.fraction = (s.fraction + a).min(1.0);
                let target = whole(s.fraction * f64_of(s.depth)).min(s.depth);
                let take = target - s.removed;
                if take > 0 {
                    s.removed = target;
                    out.push((at, take));
                }
            }
        }
        out.sort_by_key(|(k, _)| *k);
        out
    }

    /// The height units this stroke has taken from `at` so far: the bank stood that much higher there before it.
    #[must_use]
    pub fn removed(&self, at: CellIndex) -> i64 {
        self.touched
            .binary_search_by_key(&at, |(k, _)| *k)
            .ok()
            .and_then(|i| self.touched.get(i))
            .map_or(0, |(_, s)| s.removed)
    }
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
