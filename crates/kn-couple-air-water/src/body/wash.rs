//! The wings of one body in each other's wash (`air-water-aero.md` §2.4): a tailplane in its wing's downwash, a wing's
//! two halves as one wing, a biplane's planes.
//!
//! Every wing's circulation changes the air of all the others, so they are solved in turn, each in the wash of the rest
//! as last solved, until none changes; one wing alone is solved once, as it was. A tailplane barely answers its wing
//! and settles in two or three rounds; two halves of a wing take more.

use kn_math::DVec3;

use super::Mounted;

/// The most rounds a step takes.
const ROUNDS: usize = 40;
/// The wings have settled when no circulation changes by more than this fraction of the largest.
const SETTLED: f64 = 1e-10;

/// For each pair of wings, the velocity per unit circulation of each strip of the second at each control point of the
/// first, body axes.
pub(super) struct Wash {
    /// By reader, then by the wing that washes it: rows of control points, a weight a strip.
    pairs: Vec<Vec<Vec<DVec3>>>,
    /// Where each wing's wake trails and two ways square to it, its own axes.
    wakes: Vec<(DVec3, [DVec3; 2])>,
    /// As `pairs`, how the wash at each control point goes as that wake turns towards either way, once [`Wash::turned`] has found it.
    slopes: Vec<Vec<Vec<[DVec3; 2]>>>,
}

/// The way the wake of `m` trails, its own axes, in `air` at the body's centre as it turns at `spin`.
fn wake(m: &Mounted, air: DVec3, spin: DVec3) -> DVec3 {
    m.turn.inverse() * (air - spin.cross(m.origin)).normalize_or_zero()
}

impl Wash {
    /// The weights with every wing's wake carried off by the air it meets: `air` at the body's centre less what its
    /// `spin` gives the wing's origin.
    pub(super) fn new(wings: &[Mounted], air: DVec3, spin: DVec3) -> Self {
        if wings.len() < 2 {
            return Self { pairs: Vec::new(), wakes: Vec::new(), slopes: Vec::new() };
        }
        let pair = |k: usize, reader: &Mounted, j: usize, m: &Mounted| {
            if j == k {
                return Vec::new();
            }
            let (back, strips) = (m.turn.inverse(), m.wing.strips().len());
            let wake = wake(m, air, spin);
            let mut weights = vec![DVec3::ZERO; reader.wing.strips().len() * strips];
            for (p, row) in reader.wing.control_points().zip(weights.chunks_mut(strips.max(1))) {
                let at = reader.origin + reader.turn * p;
                m.wing.wash_weights(back * (at - m.origin), wake, row);
                for w in row {
                    *w = m.turn * *w;
                }
            }
            weights
        };
        let row = |(k, reader)| wings.iter().enumerate().map(|(j, m)| pair(k, reader, j, m)).collect();
        let ways = |m: &Mounted| {
            let wake = wake(m, air, spin);
            let ways = if wake == DVec3::ZERO { [DVec3::ZERO; 2] } else { wake.any_orthonormal_pair().into() };
            (wake, ways)
        };
        Self {
            pairs: wings.iter().enumerate().map(row).collect(),
            wakes: wings.iter().map(ways).collect(),
            slopes: Vec::new(),
        }
    }

    /// With how it goes as the wakes turn, `wings` solved.
    pub(super) fn turned(mut self, wings: &[Mounted]) -> Self {
        let pair = |k: usize, reader: &Mounted, j: usize, m: &Mounted, (wake, ways): (DVec3, [DVec3; 2])| {
            if j == k {
                return Vec::new();
            }
            let back = m.turn.inverse();
            let at = |p: DVec3| back * (reader.origin + reader.turn * p - m.origin);
            let points = reader.wing.control_points();
            points.map(|p| m.wing.wash_turned(at(p), wake, ways).map(|v| m.turn * v)).collect()
        };
        let sources = || wings.iter().zip(&self.wakes).enumerate();
        if !self.pairs.is_empty() {
            let row = |(k, reader)| sources().map(|(j, (m, &wake))| pair(k, reader, j, m, wake)).collect();
            self.slopes = wings.iter().enumerate().map(row).collect();
        }
        self
    }

    /// How it goes at each control point of each wing, body axes, as the wakes turn with a change `(dv, dw)` of the `(air, spin)` past
    /// the body, for each unit of it.
    pub(super) fn tilted(
        &self,
        wings: &[Mounted],
        (air, spin): (DVec3, DVec3),
        (dv, dw): (DVec3, DVec3),
    ) -> Vec<Vec<DVec3>> {
        let turns: Vec<[f64; 2]> = wings
            .iter()
            .zip(&self.wakes)
            .map(|(m, (_, ways))| {
                let speed = (air - spin.cross(m.origin)).length().max(1e-9);
                let moved = m.turn.inverse() * (dv - dw.cross(m.origin)) / speed;
                ways.map(|e| moved.dot(e))
            })
            .collect();
        let mut out: Vec<Vec<DVec3>> = wings.iter().map(|m| vec![DVec3::ZERO; m.wing.strips().len()]).collect();
        for (points, row) in out.iter_mut().zip(&self.slopes) {
            for (slopes, [a, b]) in row.iter().zip(&turns) {
                points.iter_mut().zip(slopes).for_each(|(v, [u, w])| *v += *u * *a + *w * *b);
            }
        }
        out
    }

    /// What circulations of `each` wing's strips give control point `i` of wing `k`, body axes, its own wing's apart.
    pub(super) fn adds(&self, wings: &[Mounted], each: &[&[f64]], k: usize, i: usize) -> DVec3 {
        let others = wings.iter().zip(each).enumerate().filter(|&(j, _)| j != k);
        others
            .map(|(j, (m, g))| {
                let weights = self.weights(k, j, i, g.len());
                weights.iter().zip(*g).fold(DVec3::ZERO, |sum, (w, g)| sum + *w * *g) * m.wing.spared()
            })
            .sum()
    }

    /// The velocity a unit of each of wing `j`'s `count` strips gives control point `i` of wing `k`, body axes, in free air.
    pub(super) fn weights(&self, k: usize, j: usize, i: usize, count: usize) -> &[DVec3] {
        self.pairs.get(k).and_then(|r| r.get(j)).and_then(|w| w.get(i * count..(i + 1) * count)).unwrap_or(&[])
    }

    /// The wash of the other wings at control point `i` of wing `k`, body axes.
    pub(super) fn at(&self, wings: &[Mounted], k: usize, i: usize) -> DVec3 {
        let Some(row) = self.pairs.get(k) else { return DVec3::ZERO };
        row.iter()
            .zip(wings)
            .filter(|(weights, _)| !weights.is_empty())
            .map(|(weights, m)| {
                let n = m.wing.strips().len();
                weights.get(i * n..(i + 1) * n).map_or(DVec3::ZERO, |w| m.wing.summed(w))
            })
            .sum()
    }

    /// Solves the wings in turn with `solve` (a wing's number and the wash at each of its control points) until they
    /// settle.
    pub(super) fn settle(&self, wings: &mut [Mounted], mut solve: impl FnMut(&mut Mounted, usize, &[DVec3])) {
        let rounds = if self.pairs.is_empty() { 1 } else { ROUNDS };
        for _ in 0..rounds {
            let (mut change, mut largest) = (0.0_f64, 0.0_f64);
            for k in 0..wings.len() {
                let points = wings.get(k).map_or(0, |m| m.wing.strips().len());
                let wash: Vec<DVec3> = (0..points).map(|i| self.at(wings, k, i)).collect();
                let Some(m) = wings.get_mut(k) else { continue };
                let before = m.wing.circulation().to_vec();
                solve(m, k, &wash);
                for (a, b) in before.iter().zip(m.wing.circulation()) {
                    change = change.max((a - b).abs());
                    largest = largest.max(b.abs());
                }
            }
            if change <= SETTLED * largest {
                break;
            }
        }
    }
}

#[cfg(test)]
mod tests;
