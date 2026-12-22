//! The ground water under a worked site (`air-water-hydro.md` §2.4 item 4, `terrain.md` §10.2 Q3): a water table that rain
//! raises, that a pit dug under it draws down, and that fills the pit.
//!
//! The water flows level through the ground, faster where its table is steeper and where more of the soil under it is wet:
//! Dupuit's approximation, whose balance over time is Boussinesq's equation (J. Bear, *Dynamics of Fluids in Porous
//! Media*, 1972, ch. 8):
//!
//! ```text
//! S_y ∂h/∂t = ∇ · (T(h) ∇h) + N,   T(h) = Σ K_i · (what of layer i lies under h)
//! ```
//!
//! `S_y` is the share of the soil that drains as the table falls through it, `K` its conductivity and `N` what soaks down from
//! above. It is stepped on a square grid by explicit steps short enough to hold it steady, each edge's flow by the layers at the
//! mean of its two tables, and to the wall of a pit over half a cell, so that a steady table over one soil is Dupuit's own parabola. The table past the grid's rim is the
//! land's and stays as it was.
//!
//! Where a cell's ground lies under its table, a pit's floor or a hollow, the ground is open: the table there is the level of the
//! water standing in it, and what flows to it comes out ([`Aquifer::step`]). The water in the soil that was dug out of there went with it.

use serde::{Deserialize, Serialize};

/// The longest step, as the share of a cell's drainable water that its four edges may carry off between them: under 1.
const STEADY: f64 = 0.8;
/// The least of the ground that drains, so a bed that holds all its water still has a table.
const LEAST: f64 = 0.01;

/// A layer of the ground.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Layer {
    /// The height of its underside, m.
    pub bottom: f64,
    /// How fast it passes water, m/s.
    pub conductivity: f64,
    /// The share of it that drains when the table falls through it.
    pub drains: f64,
}

/// What is over a cell's ground water.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Over {
    /// The height of the lowest ground in it, m.
    pub floor: f64,
    /// The level of the water standing there, the floor's where none does, m.
    pub level: f64,
    /// What soaks down to the table in the step, m of water.
    pub soaks: f64,
}

/// The water under a rectangle of square cells.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Aquifer {
    size: [usize; 2],
    cell: f64,
    /// Each cell's layers, from the top down; the last one's underside lets nothing through.
    layers: Vec<Vec<Layer>>,
    /// The height of the table in each cell.
    heads: Vec<f64>,
}

impl Aquifer {
    /// Ground water under `size` cells, `cell` metres wide, row by row, each with its `layers` from the top down and the table at
    /// its height in `heads`; `None` where they are not one of each a cell.
    #[must_use]
    pub fn new(size: [usize; 2], cell: f64, layers: Vec<Vec<Layer>>, heads: Vec<f64>) -> Option<Self> {
        let cells = size[0] * size[1];
        (layers.len() == cells && heads.len() == cells && cell > 0.0).then_some(Self { size, cell, layers, heads })
    }

    /// The height of the table in cell `i`.
    #[must_use]
    pub fn head(&self, i: usize) -> Option<f64> {
        self.heads.get(i).copied()
    }

    /// Sets the table of cell `i` to stand at `height`: ground read back, or walked over again.
    pub fn set_head(&mut self, i: usize, height: f64) {
        if let Some(h) = self.heads.get_mut(i) {
            *h = height;
        }
    }

    /// Takes `water` m³ out of the ground at cell `i`: what a pit there owed it and had not. A well does the same.
    pub fn draw(&mut self, i: usize, water: f64) {
        let fall = water / (self.drains(i) * self.cell * self.cell);
        if let Some(h) = self.heads.get_mut(i) {
            *h -= fall;
        }
    }

    /// Lets the water flow for `dt` seconds under `over`; and what has come out of the ground in each cell, m³, less than nothing
    /// where the water standing there went into it.
    pub fn step(&mut self, dt: f64, over: &[Over]) -> Vec<f64> {
        let cells = self.heads.len();
        let mut out = vec![0.0; cells];
        if dt <= 0.0 || over.len() != cells {
            return out;
        }
        let area = self.cell * self.cell;
        let quickest = (0..cells).map(|i| self.passes(i, self.heads_at(i)) / self.drains(i)).fold(0.0, f64::max);
        // Four edges, each to a wall half as far.
        let steps = libm::ceil(8.0 * quickest * dt / (STEADY * area)).clamp(1.0, 1e4);
        let (part, mut left) = (dt / steps, steps);
        let mut flow = vec![0.0; cells];
        while left > 0.0 {
            left -= 1.0;
            self.flows(&mut flow, over);
            for (i, (over, out)) in over.iter().zip(&mut out).enumerate() {
                let comes = flow.get(i).copied().unwrap_or(0.0) * part + over.soaks * area / steps;
                let store = self.drains(i) * area;
                if self.rim(i) {
                    continue;
                }
                let Some(h) = self.heads.get_mut(i) else { continue };
                let rises = *h + comes / store;
                if *h < over.floor {
                    *out += (rises - over.floor).max(0.0) * store;
                    *h = rises.min(over.floor);
                } else if over.level > over.floor || comes >= 0.0 {
                    // Open: what comes stands on the ground, or goes into it out of what stands there.
                    *out += comes;
                    *h = over.level;
                } else {
                    *h = over.floor + comes / store;
                }
            }
        }
        out
    }

    fn heads_at(&self, i: usize) -> f64 {
        self.head(i).unwrap_or(0.0)
    }

    /// Whether cell `i` lies on the rim.
    fn rim(&self, i: usize) -> bool {
        let [nx, nz] = self.size;
        let (x, z) = (i % nx.max(1), i / nx.max(1));
        x == 0 || z == 0 || x + 1 == nx || z + 1 == nz
    }

    /// The share of cell `i` that drains where its table stands.
    fn drains(&self, i: usize) -> f64 {
        let h = self.heads_at(i);
        let layers = self.layers.get(i).map_or(&[][..], Vec::as_slice);
        let at = layers.iter().find(|l| h > l.bottom).or(layers.last());
        at.map_or(LEAST, |l| l.drains.max(LEAST))
    }

    /// What a metre's width of cell `i` passes down a table of slope one standing at `h`, m²/s: Σ K over the wet depth.
    fn passes(&self, i: usize, h: f64) -> f64 {
        let (mut top, mut sum) = (h, 0.0);
        for layer in self.layers.get(i).map_or(&[][..], Vec::as_slice) {
            let thick = top - layer.bottom;
            if thick > 0.0 {
                sum += thick * layer.conductivity;
                top = layer.bottom;
            }
        }
        sum
    }

    /// What flows into each cell over its four edges, m³/s.
    fn flows(&self, flow: &mut [f64], over: &[Over]) {
        flow.fill(0.0);
        let open = |i: usize| !self.rim(i) && over.get(i).is_some_and(|o| self.heads_at(i) >= o.floor);
        let [nx, nz] = self.size;
        for z in 0..nz {
            for x in 0..nx {
                let i = z * nx + x;
                let east = (x + 1 < nx).then_some(i + 1);
                let south = (z + 1 < nz).then_some(i + nx);
                for j in [east, south].into_iter().flatten() {
                    let (a, b) = (self.heads_at(i), self.heads_at(j));
                    let mean = 0.5 * (a + b);
                    // Two square cells side by side are as wide as they are far apart, and a pit's wall stands half way.
                    let near = if open(i) == open(j) { 1.0 } else { 2.0 };
                    let runs = near * 0.5 * (self.passes(i, mean) + self.passes(j, mean)) * (a - b);
                    for (k, part) in [(i, -runs), (j, runs)] {
                        if let Some(f) = flow.get_mut(k) {
                            *f += part;
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests;
