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
}

impl Wash {
    /// The weights with every wing's wake carried off by the air it meets: `air` at the body's centre less what its
    /// `spin` gives the wing's origin.
    pub(super) fn new(wings: &[Mounted], air: DVec3, spin: DVec3) -> Self {
        if wings.len() < 2 {
            return Self { pairs: Vec::new() };
        }
        let pair = |k: usize, reader: &Mounted, j: usize, m: &Mounted| {
            if j == k {
                return Vec::new();
            }
            let (back, strips) = (m.turn.inverse(), m.wing.strips().len());
            let wake = back * (air - spin.cross(m.origin)).normalize_or_zero();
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
        Self { pairs: wings.iter().enumerate().map(row).collect() }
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
