//! Currents that change along a coast (`air-water-hydro.md` §1.2): the tide's own streams and the drift that a wind or the ocean drives past, as the shore and the sea bed
//! shape them.
//!
//! Over a few tens of kilometres the sea rises and falls as one, so what the tide fills has to run in past every section: `∇·(h u) = −∂η/∂t`. Water that a level surface sets
//! going has no spin, so `u = ∇φ`; the two make one linear equation for `φ`, solved once for a coast (`∇·(h ∇φ) = −1`, `φ = 0` along the open sea) and
//! then only scaled by how fast the tide rises. The drift is the same equation with nothing to fill, `φ` that of an even stream along the open sea, once for each way. So a stream
//! quickens round a headland and through a strait, goes both ways round an island, and dies at the head of a bay. What friction and the Earth's turning would
//! bend, and the eddies behind a point, are left out.

use kn_math::DVec3;
use kn_units::{Meters, MetersPerSecond};

/// How far the solve goes down in its residual, and its most steps for each cell.
const CLOSE: f64 = 1e-10;
const TRIES: usize = 4;
/// 2⁵².
const TWO52: f64 = 4_503_599_627_370_496.0;
/// The share of the wind along the shore that a steady coastal drift runs at: `√(ρ_a C_a / ρ_w C_b)`, the wind's drag against the sea bed's, with
/// 1.3 and 2.5 thousandths.
const DRIFTS: f64 = 0.024_6;

/// A stretch of coast on a grid of square cells: its streams for a metre a second of rise and of drift.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Coast {
    /// Its corner of least `x` and `z`.
    corner: [f64; 2],
    cell: f64,
    /// Cells along `x` and along `z`.
    size: [usize; 2],
    depth: Vec<f64>,
    /// In each cell, a row at a time along `x`: the stream along `x` and `z` for the tide's rise, for a drift along `x` and one along `z`.
    streams: Vec<[[f64; 2]; 3]>,
}

/// A side of a cell: the way through it, and the cell beyond or, at the open sea, the place there.
type Side = (f64, Result<usize, (f64, f64)>);

/// The steps to a cell's four neighbours.
const WAYS: [[isize; 2]; 4] = [[1, 0], [-1, 0], [0, 1], [0, -1]];

impl Coast {
    /// The coast whose sea is `depth` metres deep at the middle of each `cell` (none on land), `size` cells along `x` and `z` from `corner`. Its open sea is where its water
    /// meets the grid's edge; water that has no way there stands still.
    #[must_use]
    pub fn new(corner: [Meters; 2], cell: Meters, size: [usize; 2], depth: impl Fn(f64, f64) -> f64) -> Self {
        let corner = corner.map(Meters::value);
        let cell = cell.value().max(1e-6);
        let mut coast = Self { corner, cell, size, depth: Vec::new(), streams: Vec::new() };
        let cells = 0..size[0] * size[1];
        coast.depth = cells.map(|i| coast.middle(i)).map(|(x, z)| depth(x, z).max(0.0)).collect();
        coast.shut();
        let even = |way: usize| move |(x, z): (f64, f64)| if way == 0 { x } else { z };
        let fields = [coast.solve(1.0, |_| 0.0), coast.solve(0.0, even(0)), coast.solve(0.0, even(1))];
        coast.streams = (0..coast.depth.len())
            .map(|i| {
                let [rise, x, z] = &fields;
                [coast.stream(i, rise, |_| 0.0), coast.stream(i, x, even(0)), coast.stream(i, z, even(1))]
            })
            .collect();
        coast
    }

    /// The middle of cell `i`.
    fn middle(&self, i: usize) -> (f64, f64) {
        let across = self.size[0].max(1);
        let at = |n: usize, from: f64| from + (f64::from(u32::try_from(n).unwrap_or(u32::MAX)) + 0.5) * self.cell;
        (at(i % across, self.corner[0]), at(i / across, self.corner[1]))
    }

    /// The cell a `way` on from `i`, if it is on the grid.
    fn beside(&self, i: usize, way: [isize; 2]) -> Option<usize> {
        let [nx, nz] = self.size;
        let x = (i % nx).checked_add_signed(way[0]).filter(|x| *x < nx)?;
        let z = (i / nx).checked_add_signed(way[1]).filter(|z| *z < nz)?;
        Some(z * nx + x)
    }

    /// The depth in cell `i`.
    fn deep(&self, i: usize) -> f64 {
        self.depth.get(i).copied().unwrap_or(0.0)
    }

    /// Makes land of the water that has no way to the open sea.
    fn shut(&mut self) {
        let edge = |i: &usize| self.deep(*i) > 0.0 && WAYS.iter().any(|w| self.beside(*i, *w).is_none());
        let mut open: Vec<usize> = (0..self.depth.len()).filter(edge).collect();
        let mut reached = vec![false; self.depth.len()];
        while let Some(i) = open.pop() {
            if let Some(seen) = reached.get_mut(i)
                && !*seen
            {
                *seen = true;
                open.extend(WAYS.iter().filter_map(|w| self.beside(i, *w)).filter(|j| self.deep(*j) > 0.0));
            }
        }
        self.depth.iter_mut().zip(reached).filter(|(_, r)| !r).for_each(|(d, _)| *d = 0.0);
    }

    /// The way through each side of cell `i`: the depth at the side over the distance the potential falls in, in cells, with the cell beyond or, at the open sea, the place its potential is told at.
    fn sides(&self, i: usize) -> [Side; 4] {
        let here = self.deep(i);
        let (x, z) = self.middle(i);
        WAYS.map(|way| match self.beside(i, way) {
            Some(j) => {
                let there = self.deep(j);
                // Half a cell of one depth, then half a cell of the other.
                let through = if here > 0.0 && there > 0.0 { 2.0 * here * there / (here + there) } else { 0.0 };
                (through, Ok(j))
            }
            None => {
                let half = |step: isize| {
                    0.5 * self.cell
                        * if step > 0 {
                            1.0
                        } else if step < 0 {
                            -1.0
                        } else {
                            0.0
                        }
                };
                (2.0 * here, Err((x + half(way[0]), z + half(way[1]))))
            }
        })
    }

    /// `φ` where the sea takes `fills` m/s and stands at `edge` along its open side, by conjugate gradients.
    fn solve(&self, fills: f64, edge: impl Fn((f64, f64)) -> f64) -> Vec<f64> {
        let n = self.depth.len();
        let sides: Vec<_> = (0..n).map(|i| self.sides(i)).collect();
        let whole: Vec<f64> = sides.iter().map(|s| s.iter().map(|(k, _)| k).sum()).collect();
        let square = self.cell * self.cell;
        // What each cell is asked for, over its own share: Jacobi's scaling.
        let scale = |i: usize| whole.get(i).filter(|w| **w > 0.0).map_or(0.0, |w| 1.0 / w);
        let mut left: Vec<f64> = sides
            .iter()
            .zip(&self.depth)
            .map(|(s, d)| {
                let told: f64 = s.iter().filter_map(|(k, to)| to.err().map(|at| k * edge(at))).sum();
                if *d > 0.0 { told + fills * square } else { 0.0 }
            })
            .collect();
        let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
        let mut phi = vec![0.0; n];
        let mut near: Vec<f64> = left.iter().enumerate().map(|(i, r)| r * scale(i)).collect();
        let mut way = near.clone();
        let mut size = dot(&left, &near);
        let done = size * CLOSE * CLOSE;
        for _ in 0..TRIES * n {
            if size <= done || size <= 0.0 {
                break;
            }
            let pushed: Vec<f64> = sides
                .iter()
                .zip(&whole)
                .zip(&way)
                .map(|((s, w), here)| {
                    let round: f64 =
                        s.iter().filter_map(|(k, to)| to.ok().and_then(|j| way.get(j)).map(|p| k * p)).sum();
                    w * here - round
                })
                .collect();
            let step = size / dot(&way, &pushed);
            phi.iter_mut().zip(&way).for_each(|(p, d)| *p += step * d);
            left.iter_mut().zip(&pushed).for_each(|(r, a)| *r -= step * a);
            near = left.iter().enumerate().map(|(i, r)| r * scale(i)).collect();
            let next = dot(&left, &near);
            way.iter_mut().zip(&near).for_each(|(d, z)| *d = z + next / size * *d);
            size = next;
        }
        phi
    }

    /// The stream in cell `i` down the potential `phi`: the mean of what goes through its two sides each way, over its depth.
    fn stream(&self, i: usize, phi: &[f64], edge: impl Fn((f64, f64)) -> f64) -> [f64; 2] {
        let (here, at) = (self.deep(i), phi.get(i).copied().unwrap_or(0.0));
        if here <= 0.0 {
            return [0.0; 2];
        }
        let through = self.sides(i).map(|(k, to)| {
            k * (to.map_or_else(&edge, |j| phi.get(j).copied().unwrap_or(0.0)) - at) / (self.cell * here)
        });
        let [east, west, north, south] = through;
        [0.5 * (east - west), 0.5 * (north - south)]
    }

    /// The current at (`x`, `z`) with the tide rising at `rate` and the open sea drifting at `drift`, m/s: none off the grid or on land.
    #[must_use]
    pub fn current(&self, (x, z): (f64, f64), rate: MetersPerSecond, drift: DVec3) -> DVec3 {
        let [cx, cz] = self.corner;
        let (fx, fz) = ((x - cx) / self.cell - 0.5, (z - cz) / self.cell - 0.5);
        let (ix, iz) = (fx.floor(), fz.floor());
        let mut sum = DVec3::ZERO;
        let mut share = 0.0;
        for (sx, sz) in [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)] {
            let Some(i) = self.cell_at(ix + sx, iz + sz).filter(|i| self.deep(*i) > 0.0) else { continue };
            let weight = (1.0 - (fx - ix - sx).abs()) * (1.0 - (fz - iz - sz).abs());
            let Some([rise, east, north]) = self.streams.get(i) else { continue };
            let along = |n: usize| {
                let of = |s: &[f64; 2]| s.get(n).copied().unwrap_or(0.0);
                of(rise) * rate.value() + of(east) * drift.x + of(north) * drift.z
            };
            sum += DVec3::new(along(0), 0.0, along(1)) * weight;
            share += weight;
        }
        if share > 0.0 { sum / share } else { DVec3::ZERO }
    }

    /// The cell `x` and `z` on, if it is on the grid.
    fn cell_at(&self, x: f64, z: f64) -> Option<usize> {
        // A whole number under 2⁵² added to it stands in its last bits.
        let index = |v: f64, n: usize| {
            let whole = (v.max(0.0) + TWO52).to_bits() - TWO52.to_bits();
            usize::try_from(whole).ok().filter(|i| v >= 0.0 && *i < n)
        };
        Some(index(z, self.size[1])? * self.size[0] + index(x, self.size[0])?)
    }
}

/// The drift that a steady `wind` (10 m, world axes) keeps going along a shore whose length runs along `shore`: the wind's drag against the sea bed's.
#[must_use]
pub fn drift(wind: DVec3, shore: DVec3) -> DVec3 {
    let along = shore.normalize_or_zero();
    along * (wind.dot(along) * DRIFTS)
}

#[cfg(test)]
mod tests {
    use super::*;

    const KM: f64 = 1000.0;

    fn grid(size: [usize; 2], depth: impl Fn(f64, f64) -> f64) -> Coast {
        Coast::new([Meters::ZERO; 2], Meters::new(500.0), size, depth)
    }

    /// A long inlet 1 km wide shut at its head: the stream at any section fills what lies past it, `r L / h` by hand; an open sea of one depth lets a drift through as it is.
    #[test]
    fn a_stream_fills_what_lies_past_it() {
        let inlet =
            grid([40, 6], |x, z| if (KM..2.0 * KM).contains(&z) && x < 18.0 * KM { 10.0 + x / KM } else { 0.0 });
        let rate = MetersPerSecond::new(2.0e-4);
        for x in [2.25, 6.25, 12.25] {
            let is = inlet.current((x * KM, 1.5 * KM), rate, DVec3::ZERO);
            // The mean of the sections either side, over the cell's own depth.
            let hand = 2.0e-4 * (18.0 - x) * KM / (10.0 + x);
            assert!((is.x / hand - 1.0).abs() < 1e-6 && is.z.abs() < 1e-12, "{is} for {hand}");
        }
        let sea = grid([12, 10], |_, _| 25.0);
        let is = sea.current((3.1 * KM, 2.2 * KM), MetersPerSecond::ZERO, DVec3::new(0.4, 0.0, -0.3));
        assert!((is - DVec3::new(0.4, 0.0, -0.3)).length() < 1e-8, "{is}");
    }

    /// Past a headland that shuts half of a 10 km sound the drift runs twice as fast in the mean, faster at its point, and as much water goes through every section.
    #[test]
    fn a_drift_quickens_round_a_headland() {
        let sound = grid([60, 22], |x, z| {
            let shut = z < 5.5 * KM && (14.0 * KM..16.0 * KM).contains(&x);
            if shut || !(0.5 * KM..10.5 * KM).contains(&z) { 0.0 } else { 20.0 }
        });
        let through = |x: f64| {
            let each = (1..21_u32)
                .map(|n| sound.current((x, (f64::from(n) + 0.5) * 500.0), MetersPerSecond::ZERO, DVec3::X).x);
            each.sum::<f64>() / 20.0
        };
        let (far, at) = (through(2.25 * KM), through(14.75 * KM));
        let point = sound.current((14.75 * KM, 5.75 * KM), MetersPerSecond::ZERO, DVec3::X).x;
        println!("{far} {at} at the point {point}");
        assert!((at / far - 1.0).abs() < 1e-6);
        assert!(point > 2.3 * far && sound.current((14.75 * KM, KM), MetersPerSecond::ZERO, DVec3::X) == DVec3::ZERO);
    }
}
