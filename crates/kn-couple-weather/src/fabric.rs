//! Coated cloth as a net of threads (`docs/catalogue/body.md`, `fabric_cover`): a tarpaulin, a soft top, a curtain side.
//!
//! The sheet is square cells of its own weight at their corners, joined along the threads and, much more softly, across the cells. It pulls and cannot push: pushed, it folds.
//!
//! ```text
//! T = k ε   (ε > 0)          k: 40 kN/m along the threads, a twentieth of it across them
//! ```
//!
//! - **Solving.** Its threads are far too stiff to be stepped by their forces, so they are met as compliant distances (Macklin, Müller and Chentanez 2016, *XPBD*), once each in steps of half a millisecond, which small steps
//!   do better than many rounds in long ones (Macklin et al. 2019, *Small steps in physics simulation*).
//! - **Strength.** A sheet of 680 g/m² bears 3,000 N on a strip 5 cm wide, and 300 N tear it on from a cut (EN ISO 1421 and DIN 53363, as a maker's sheet for 680 g pool covers prints them): a tenth of what a cell's
//!   width bears sound. So it holds almost anything until it has a hole, and then runs open.

use kn_math::{DVec3, det};

/// A cloth.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cloth {
    /// Its weight, kg/m².
    pub weight: f64,
    /// How hard it pulls along its threads, N/m for each unit of stretch.
    pub stiff: f64,
    /// What a metre's width of it bears, N/m.
    pub bears: f64,
    /// What tears it on from a cut, N.
    pub tears: f64,
}

impl Cloth {
    /// PVC on polyester, 680 g/m², half a millimetre thick. Its stiffness is an **estimate**: such cloths' threads straighten first, and an eighth of their pull at parting stretches it by a sixth.
    pub const LORRY: Self = Self { weight: 0.68, stiff: 40e3, bears: 57e3, tears: 300.0 };

    /// The same after `years` in the sun: a sixth of its strength goes each year at first (an estimate).
    #[must_use]
    pub fn after(self, years: f64) -> Self {
        let left = det::exp(-years / 6.0);
        Self { bears: self.bears * left, tears: self.tears * left, ..self }
    }
}

/// How much softer it is across its threads than along them.
const SKEW: f64 = 0.05;
/// How much stronger its hem is, folded over a tape.
const HEM: f64 = 4.0;
/// The step it is solved in, s.
pub const FINE: f64 = 1.0 / 1_920.0;

/// One stretch between two corners.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Thread {
    ends: [usize; 2],
    long: f64,
    stiff: f64,
    /// What it bears whole, and what tears it from a cut beside it, N; nothing across the cells.
    limits: Option<[f64; 2]>,
    /// The two stretches beside it, which a cut comes from.
    beside: [Option<usize>; 2],
    parted: bool,
    /// Its pull over the last step, N.
    pull: f64,
}

/// A sheet of cloth.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Sheet {
    /// How many corners it has along and across.
    size: [usize; 2],
    cell: f64,
    /// Each corner's weight, kg.
    masses: Vec<f64>,
    at: Vec<DVec3>,
    going: Vec<DVec3>,
    threads: Vec<Thread>,
    /// Corners where something has pulled out of it: a cut starts there.
    cut: Vec<bool>,
    /// Whether nothing parts just now: it is being laid.
    spared: bool,
}

/// A cell of it, as whoever presses on it sees it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cell {
    /// Its middle, how that moves, and its face, as long as it is large, m².
    pub middle: DVec3,
    /// See [`Cell::middle`].
    pub moves: DVec3,
    /// See [`Cell::middle`].
    pub face: DVec3,
    /// Its corners.
    pub corners: [usize; 4],
}

impl Sheet {
    /// A sheet of `cloth` in cells of `cell`, m, `size` corners along and across, its corner `(i, j)` where `lies` puts it.
    #[must_use]
    pub fn new(cloth: &Cloth, cell: f64, size: [usize; 2], lies: impl Fn(usize, usize) -> DVec3) -> Self {
        let [n, m] = size;
        let index = |i: usize, j: usize| j * n + i;
        let rim = |i: usize, last: usize| i == 0 || i + 1 == last;
        let mut masses = Vec::with_capacity(n * m);
        let mut at = Vec::with_capacity(n * m);
        for j in 0..m {
            for i in 0..n {
                let half = |edge: bool| if edge { 0.5 } else { 1.0 };
                masses.push(cloth.weight * cell * cell * half(rim(i, n)) * half(rim(j, m)));
                at.push(lies(i, j));
            }
        }
        let mut threads = Vec::new();
        let limits = |hem: bool| {
            let strong = if hem { HEM } else { 1.0 };
            Some([cloth.bears * cell * strong, cloth.tears * strong])
        };
        // One along its rim stands for half a cell's width.
        let width = |hem: bool| cloth.stiff * cell * if hem { 0.5 } else { 1.0 };
        // Along: `(n − 1) m` of them in rows, then across: `n (m − 1)`.
        let (along, across) = ((n - 1) * m, n * (m - 1));
        for j in 0..m {
            for i in 0..n - 1 {
                let k = j * (n - 1) + i;
                let beside = [(j > 0).then(|| k - (n - 1)), (j + 1 < m).then(|| k + (n - 1))];
                let ends = [index(i, j), index(i + 1, j)];
                threads.push(Thread::new(ends, cell, width(rim(j, m)), limits(rim(j, m)), beside));
            }
        }
        for j in 0..m - 1 {
            for i in 0..n {
                let k = along + j * n + i;
                let beside = [(i > 0).then(|| k - 1), (i + 1 < n).then(|| k + 1)];
                let ends = [index(i, j), index(i, j + 1)];
                threads.push(Thread::new(ends, cell, width(rim(i, n)), limits(rim(i, n)), beside));
            }
        }
        let long = cell * core::f64::consts::SQRT_2;
        for j in 0..m - 1 {
            for i in 0..n - 1 {
                for ends in [[index(i, j), index(i + 1, j + 1)], [index(i + 1, j), index(i, j + 1)]] {
                    threads.push(Thread::new(ends, long, SKEW * cloth.stiff * cell, None, [None; 2]));
                }
            }
        }
        debug_assert_eq!(threads.len(), along + across + 2 * (n - 1) * (m - 1));
        let going = vec![DVec3::ZERO; n * m];
        Self { size, cell, masses, at, going, threads, cut: vec![false; n * m], spared: false }
    }

    /// How many corners it has along and across.
    #[must_use]
    pub const fn size(&self) -> [usize; 2] {
        self.size
    }

    /// The corner `i` along and `j` across, if it has one.
    #[must_use]
    pub fn corner(&self, i: usize, j: usize) -> Option<usize> {
        let [n, m] = self.size;
        (i < n && j < m).then(|| j * n + i)
    }

    /// Where its corners are, rows along it.
    #[must_use]
    pub fn at(&self) -> &[DVec3] {
        &self.at
    }

    /// How its corners move.
    #[must_use]
    pub fn going(&self) -> &[DVec3] {
        &self.going
    }

    /// Something pulls out of corner `k`, and leaves a cut there.
    pub fn cuts(&mut self, k: usize) {
        if let Some(c) = self.cut.get_mut(k) {
            *c = true;
        }
    }

    /// Has nothing in it part while `on`, as while it is laid out and tied.
    pub const fn spare(&mut self, on: bool) {
        self.spared = on;
    }

    /// The hardest pull along any of its threads over the last step, N for a metre's width.
    #[must_use]
    pub fn pulled(&self) -> f64 {
        self.threads.iter().filter(|t| t.limits.is_some()).map(|t| t.pull).fold(0.0, f64::max) / self.cell
    }

    /// How long it is torn, m.
    #[must_use]
    pub fn torn(&self) -> f64 {
        self.threads.iter().filter(|t| t.parted).fold(0.0, |long, _| long + self.cell)
    }

    /// Its cells that are still whole: those with no more than one side parted.
    pub fn cells(&self) -> impl Iterator<Item = Cell> + '_ {
        let [n, m] = self.size;
        let along = (n - 1) * m;
        let gone = move |k: usize| self.threads.get(k).is_none_or(|t| t.parted);
        (0..m - 1).flat_map(move |j| (0..n - 1).map(move |i| (i, j))).filter_map(move |(i, j)| {
            let sides = [j * (n - 1) + i, (j + 1) * (n - 1) + i, along + j * n + i, along + j * n + i + 1];
            if sides.into_iter().filter(|k| gone(*k)).count() > 1 {
                return None;
            }
            let corners = [j * n + i, j * n + i + 1, (j + 1) * n + i + 1, (j + 1) * n + i];
            let of = |from: &[DVec3]| -> Option<[DVec3; 4]> {
                let [a, b, c, d] = corners.map(|k| from.get(k).copied());
                Some([a?, b?, c?, d?])
            };
            let ([a, b, c, d], moves) = (of(&self.at)?, of(&self.going)?);
            let middle = 0.25 * (a + b + c + d);
            let face = 0.5 * (d - b).cross(c - a);
            Some(Cell { middle, moves: 0.25 * moves.into_iter().sum::<DVec3>(), face, corners })
        })
    }

    /// `dt` s on under `pushes`, N on each corner beside its weight, with `holds` keeping corners off what is under it and tied to what holds them: it is given every corner's place, where it was, and its share of a
    /// kilogram's give, and moves it.
    pub fn step(
        &mut self,
        dt: f64,
        gravity: DVec3,
        pushes: &[DVec3],
        mut holds: impl FnMut(usize, &mut DVec3, DVec3, f64),
    ) {
        let rounds = (dt / FINE).round().max(1.0);
        let h = dt / rounds;
        self.threads.iter_mut().for_each(|t| t.pull = 0.0);
        let mut was = self.at.clone();
        let mut done = 0.0;
        while done < rounds {
            done += 1.0;
            was.copy_from_slice(&self.at);
            for (((at, going), push), mass) in self.at.iter_mut().zip(&mut self.going).zip(pushes).zip(&self.masses) {
                *going += h * (gravity + *push / *mass);
                *at += h * *going;
            }
            for thread in &mut self.threads {
                thread.meet(&mut self.at, &self.masses, h, 1.0 / rounds);
            }
            for (k, ((at, old), mass)) in self.at.iter_mut().zip(&was).zip(&self.masses).enumerate() {
                holds(k, at, *old, 1.0 / mass);
            }
            for ((going, at), old) in self.going.iter_mut().zip(&self.at).zip(&was) {
                *going = (*at - *old) / h;
            }
        }
        if !self.spared {
            self.part();
        }
    }

    /// Parts what is pulled past what it bears: whole, or beside a cut.
    fn part(&mut self) {
        let parted: Vec<usize> = (0..self.threads.len())
            .filter(|k| {
                let Some(t) = self.threads.get(*k) else { return false };
                let Some([whole, beside]) = t.limits else { return false };
                let slit = t.beside.into_iter().flatten().any(|b| self.threads.get(b).is_some_and(|b| b.parted));
                let holed = t.ends.into_iter().any(|e| self.cut.get(e).copied().unwrap_or(false));
                !t.parted && t.pull > if slit || holed { beside } else { whole }
            })
            .collect();
        for k in parted {
            if let Some(t) = self.threads.get_mut(k) {
                t.parted = true;
            }
        }
    }
}

impl Thread {
    const fn new(
        ends: [usize; 2],
        long: f64,
        width: f64,
        limits: Option<[f64; 2]>,
        beside: [Option<usize>; 2],
    ) -> Self {
        Self { ends, long, stiff: width / long, limits, beside, parted: false, pull: 0.0 }
    }

    /// Pulls its ends together as far as its stretch asks over `h` s, and counts `share` of the pull.
    fn meet(&mut self, at: &mut [DVec3], masses: &[f64], h: f64, share: f64) {
        let [a, b] = self.ends;
        let (Some(p), Some(q)) = (at.get(a).copied(), at.get(b).copied()) else { return };
        let way = q - p;
        let long = way.length();
        let over = long - self.long;
        if self.parted || over <= 0.0 {
            return;
        }
        let gives = |k: usize| masses.get(k).map_or(0.0, |m| 1.0 / m);
        let (u, v) = (gives(a), gives(b));
        // Met once a step in rows, each stretch sees what the one before it has just moved their corner by: in a sheet at rest that is one corner's give, which is
        // taken off here, so that it is as stretched as its threads make it.
        let meets = over / (0.5 * (u + v) + 1.0 / (self.stiff * h * h));
        self.pull += share * meets / (h * h);
        let along = way / long * meets;
        if let Some(p) = at.get_mut(a) {
            *p += u * along;
        }
        if let Some(q) = at.get_mut(b) {
            *q -= v * along;
        }
    }
}

#[cfg(test)]
mod tests;
