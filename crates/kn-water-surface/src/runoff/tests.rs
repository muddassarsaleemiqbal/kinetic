//! RO-1 to RO-7 (`air-water-hydro.md` §9.1). RO-8, a site in a cloudburst against its share of the frame, is a time, and
//! runs with the stress scenes.

use super::flow::G;
use super::*;

mod erosion;
mod pond;
mod reach;
mod water;

const CELL: f64 = 0.125;
/// The terrain's tick of soil, kg.
const TICK: f64 = 625e-9;

/// Bare ground water does not cut.
const ROCK: [Erodible; KINDS] = [Erodible { rill: 0.0, critical: 0.0, fall: 0.0, drops: 0.0 }; KINDS];

/// A flume: water leaves by its low end alone.
const CHUTE: Edges = [[Edge::Wall, Edge::Open], [Edge::Wall; 2]];

/// Seconds as ticks.
fn ticks(seconds: f64) -> u32 {
    let mut n = 0;
    while f64::from(n) < seconds * f64::from(TICK_RATE) {
        n += 1;
    }
    n
}

/// A depth in metres as whole nanometres.
fn nm(depth: f64) -> u32 {
    let mut out = 0u32;
    let mut left = depth * 1e9;
    for bit in (0..32).rev() {
        let w = f64::from(1u32 << bit);
        if left >= w {
            left -= w;
            out |= 1 << bit;
        }
    }
    out
}

/// A count as a double.
fn real(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap())
}

/// Ground by a function of where a cell's centre lies, m along x and z.
fn heights([nx, nz]: [usize; 2], at: impl Fn(f64, f64) -> f64) -> Vec<f64> {
    (0..nx * nz).map(|i| at((real(i % nx) + 0.5) * CELL, (real(i / nx) + 0.5) * CELL)).collect()
}
