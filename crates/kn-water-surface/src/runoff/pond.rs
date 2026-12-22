//! Where water comes to rest once it has had the time to: down each slope, into the hollows, over their lowest rims into
//! the next ones, and off the ground that has an open edge. A time skip asks this in place of the hours of flow between.
//!
//! The ground is flooded from its edges inward, lowest first (R. Barnes, C. Lehman and D. Mulla, "Priority-flood: an optimal
//! depression-filling and watershed-labeling algorithm for digital elevation models", *Computers & Geosciences* 62, 2014), which gives each
//! cell the neighbour its water leaves by, and each hollow its rim. Then the water goes down that tree from its far ends, and
//! each hollow fills from its lowest cell until it spills (the idea of K. L. Callaghan and A. D. Wickert's "Computing water flow through
//! complex landscapes", *Earth Surface Dynamics* 7, 2019).
//!
//! A hollow within a hollow is filled with the larger one: water in the higher of two pits that share a rim moves to the lower
//! until that is full, a simplification that keeps the volume right.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use super::window::{Edge, FILM, NM, Runoff};

/// A height that sorts: metres, compared as IEEE 754's total order has them.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Height(f64);

impl Eq for Height {}

impl PartialOrd for Height {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Height {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.0.total_cmp(&other.0)
    }
}

/// The ground as flooding it found it.
struct Tree {
    /// The cells, each after the one its water leaves by.
    order: Vec<usize>,
    /// The cell each one's water leaves by; none at the edge.
    down: Vec<Option<usize>>,
    /// The hollow each cell lies in, if any.
    hollow: Vec<Option<usize>>,
    /// Each hollow's rim, m, and its first cell inside it, whose `down` its water spills by.
    rims: Vec<(f64, usize)>,
}

impl Tree {
    /// Floods the window `size` cells along x and z over `heights` from its open sides in; `None` where it is walled all round.
    fn flood(size: [usize; 2], edges: [[Edge; 2]; 2], heights: &[f64]) -> Option<Self> {
        let [nx, nz] = size;
        let height = |i: usize| heights.get(i).copied().unwrap_or(0.0);
        let mut tree = Self {
            order: Vec::with_capacity(heights.len()),
            down: vec![None; nx * nz],
            hollow: vec![None; nx * nz],
            rims: Vec::new(),
        };
        let mut seen = vec![false; nx * nz];
        // The dry land lowest first; and the hollow being flooded, before any of it.
        let (mut dry, mut wet) = (BinaryHeap::new(), Vec::new());
        for (i, seen) in seen.iter_mut().enumerate() {
            let (x, z) = (i % nx.max(1), i / nx.max(1));
            let sides = [[x == 0, x + 1 == nx], [z == 0, z + 1 == nz]];
            let open = sides.as_flattened().iter().zip(edges.as_flattened()).any(|(at, e)| *at && *e == Edge::Open);
            if open {
                *seen = true;
                dry.push(Reverse((Height(height(i)), i)));
            }
        }
        if dry.is_empty() {
            return None;
        }
        while let Some((level, i)) = wet.pop().or_else(|| dry.pop().map(|Reverse((h, i))| (h.0, i))) {
            tree.order.push(i);
            let (x, z) = (i % nx.max(1), i / nx.max(1));
            let beside = [
                (x > 0).then(|| i - 1),
                (x + 1 < nx).then_some(i + 1),
                (z > 0).then(|| i - nx),
                (z + 1 < nz).then_some(i + nx),
            ];
            for n in beside.into_iter().flatten() {
                let Some(new) = seen.get_mut(n).filter(|s| !**s) else { continue };
                *new = true;
                if let Some(down) = tree.down.get_mut(n) {
                    *down = Some(i);
                }
                let own = height(n);
                if own >= level {
                    dry.push(Reverse((Height(own), n)));
                    continue;
                }
                let within = tree.hollow.get(i).copied().flatten().unwrap_or(tree.rims.len());
                if within == tree.rims.len() {
                    tree.rims.push((level, n));
                }
                if let Some(hollow) = tree.hollow.get_mut(n) {
                    *hollow = Some(within);
                }
                wet.push((level, n));
            }
        }
        Some(tree)
    }
}

/// `metres` as whole nanometres, none for less than nothing, rounded down.
fn nanometres(metres: f64) -> u64 {
    const TWO52: f64 = 4_503_599_627_370_496.0;
    let nm = libm::floor(metres * NM).clamp(0.0, TWO52 - 1.0);
    (nm + TWO52).to_bits() - TWO52.to_bits()
}

/// Fills the hollow of `cells`, each its place and its height, with `pool` nm of water up to `rim`, m: what it gives each cell, and what
/// spills.
fn fill(cells: &mut [(usize, f64)], mut pool: u64, rim: f64) -> (Vec<(usize, u64)>, u64) {
    cells.sort_unstable_by(|a, b| a.1.total_cmp(&b.1).then(a.0.cmp(&b.0)));
    let room = |to: f64, from: f64| nanometres(to - from);
    let Some(&(_, floor)) = cells.first() else { return (Vec::new(), pool) };
    // A cell holds no more than a count does, 4.29 m with its film.
    let rim = rim.min(floor + f64::from(u32::MAX - FILM) / NM);
    // Raised together from each cell's height to the next one's.
    let (mut level, mut under) = (floor, 0_u64);
    let mut heights = cells.iter().map(|c| c.1).skip(1).chain([rim]);
    let mut deep = 0_u64;
    loop {
        under += 1;
        let Some(next) = heights.next() else { break };
        let step = room(next, level);
        if step.saturating_mul(under) >= pool {
            deep += pool / under;
            pool %= under;
            break;
        }
        pool -= step * under;
        deep += step;
        level = next;
    }
    let top = room(rim, floor);
    let mut out: Vec<(usize, u64)> = cells
        .iter()
        .take(usize::try_from(under).unwrap_or(usize::MAX))
        .map(|&(i, h)| (i, deep.saturating_sub(room(h, floor))))
        .collect();
    // The odd nanometres that do not go round all of them lie in the lowest.
    if deep < top
        && let Some(lowest) = out.first_mut()
    {
        lowest.1 += core::mem::take(&mut pool);
    }
    (out, pool)
}

impl Runoff {
    /// Lets all the water that runs over ground at `heights` come to rest: as it would hours after the last rain, but for what
    /// soaks in on the way. What leaves over an open side is counted with the rest that did ([`Runoff::left`]).
    pub fn rest(&mut self, heights: &[f64]) {
        let film = u64::from(FILM);
        let put = |water: &mut Vec<u32>, i: usize, nm: u64| {
            if let Some(w) = water.get_mut(i) {
                *w = u32::try_from(nm).unwrap_or(u32::MAX);
            }
        };
        self.moving.fill([0.0; 2]);
        let height = |i: usize| heights.get(i).copied().unwrap_or(0.0);
        let Some(tree) = Tree::flood(self.size, self.edges, heights) else {
            let pool = self.water.iter().map(|&w| u64::from(w)).sum();
            let mut cells: Vec<_> = (0..self.water.len()).map(|i| (i, height(i))).collect();
            self.water.fill(0);
            for (i, nm) in fill(&mut cells, pool, f64::INFINITY).0 {
                put(&mut self.water, i, nm);
            }
            return;
        };
        let mut carry = vec![0_u64; self.water.len()];
        let mut pools: Vec<(u64, Vec<(usize, f64)>)> = vec![(0, Vec::new()); tree.rims.len()];
        for &i in tree.order.iter().rev() {
            let all = u64::from(self.water(i)) + carry.get(i).copied().unwrap_or(0);
            let stays = all.min(film);
            put(&mut self.water, i, stays);
            let mut goes = all - stays;
            if let Some(k) = tree.hollow.get(i).copied().flatten()
                && let (Some((pool, cells)), Some(&(rim, first))) = (pools.get_mut(k), tree.rims.get(k))
            {
                *pool += goes;
                cells.push((i, height(i)));
                if i != first {
                    continue;
                }
                let (stand, spill) = fill(cells, *pool, rim);
                for (cell, nm) in stand {
                    let lies = u64::from(self.water(cell));
                    put(&mut self.water, cell, lies + nm);
                }
                goes = spill;
            }
            match tree.down.get(i).copied().flatten() {
                Some(to) => {
                    if let Some(c) = carry.get_mut(to) {
                        *c += goes;
                    }
                }
                None => self.left.water += goes,
            }
        }
        self.found();
    }
}
