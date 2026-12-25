//! A machine that is nothing but shafts, each turning about an axis that stands still: a driveline on its housing.
//!
//! Held by its bearings a shaft has one motion, its turning, and its bearings do no work. So the equations of the machine
//! are those of its shafts' speeds alone (Lagrange's, in the coordinates the bearings leave: Featherstone, *Rigid Body Dynamics
//! Algorithms*, 2008, section 3.2), one unknown a shaft where [`Solver`](crate::Solver) has six for the body and six for its hinge. What
//! ties them, gears, clutches, brakes, springs, are the same external rows under the same laws (`rows/stand.rs`), each
//! scalar in a few speeds: a soft line `g u + σ λ = b` is folded into the shafts' matrix as `gᵀ g / σ`, which leaves it symmetric
//! and positive definite, a constant push into its right side. The passes are the solver's own: solve, go as far
//! towards the answer as the convex function they minimise falls, lay each row's line there, and again while one moved.
#![expect(
    clippy::indexing_slicing,
    reason = "every end's shaft is checked as its row is taken, and the matrix is made for the shafts there are"
)]

use kn_math::det;

use crate::external::{Given, Law};
use crate::rows::{Stand, late};
use crate::step::{AGAIN, TOGETHER, least};

/// The most shafts a row of this kind joins, or two that share a friction ellipse.
const ENDS: usize = 6;

/// A shaft for the coming step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Shaft {
    /// Its inertia about its axis, kg·m².
    pub inertia: f64,
    /// The moment about its axis, N·m.
    pub effort: f64,
    /// How much that moment falls for each rad/s it turns at as the step ends, N·m·s: its drive's line.
    pub fall: f64,
    /// Its damper, N·m·s.
    pub damping: f64,
    /// How fast it turns, rad/s: as the step begins, and after it as it ends.
    pub rate: f64,
}

impl Shaft {
    /// The impulse its damper and its drive's fall take over a step of `h`, N·m·s, for each rad/s it begins with and each it ends with
    /// (`rows::late`, `rows::late_of`).
    #[must_use]
    pub const fn drags(&self, h: f64) -> [f64; 2] {
        let drag = h * self.damping;
        let late = late(drag / self.inertia);
        [drag * (1.0 - late), drag * late + h * self.fall]
    }
}

/// A row on shafts: each shaft's place and how fast the row goes for each rad/s of it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ShaftRow {
    /// Its shafts.
    pub ends: [Option<(usize, f64)>; 3],
    /// Its law.
    pub law: Law,
    /// The row that shares a friction ellipse with it, as [`External::partner`](crate::External::partner).
    pub partner: Option<usize>,
}

/// A row, or a pair, on the shafts it moves.
#[derive(Clone, Copy, Debug, Default)]
struct Tie {
    on: Stand,
    shafts: [usize; ENDS],
    many: usize,
    /// Each of its rows' rate for each rad/s of each shaft.
    gear: [[f64; ENDS]; 2],
}

/// The storage a solve works in, which it leaves nothing in that the next one reads: one a thread is enough.
#[derive(Clone, Debug, Default)]
pub struct Shafts {
    ties: Vec<Tie>,
    /// The rows that hold nothing whatever the rates, which no solve has to know of.
    idle: Vec<usize>,
    /// The matrix's lower half, by rows, and the right side.
    matrix: Vec<f64>,
    right: Vec<f64>,
    /// The rates the rows' lines are laid at.
    trial: Vec<f64>,
}

impl Tie {
    /// Takes the place of the tie that stood here, for `n` of the rows `of`.
    fn renew(&mut self, (of, n): ([usize; 2], usize), rows: &[ShaftRow], shafts: usize) {
        self.on.renew((of, n));
        (self.many, self.gear) = (0, [[0.0; ENDS]; 2]);
        for (r, &of) in of.iter().enumerate().take(n) {
            for &(shaft, gear) in rows.get(of).iter().flat_map(|r| r.ends.iter().flatten()).filter(|e| e.0 < shafts) {
                let slot = self.shafts[..self.many].iter().position(|&s| s == shaft).unwrap_or(self.many);
                self.shafts[slot] = shaft;
                self.many = self.many.max(slot + 1);
                self.gear[r][slot] += gear;
            }
        }
    }

    /// Its rows' sums of `of`, by the shafts' places, each with the row's gear to it.
    fn sums(&self, of: impl Fn(usize, f64) -> f64) -> [f64; 2] {
        let row = |r: usize| self.gear[r].iter().zip(&self.shafts).take(self.many).map(|(&g, &s)| of(s, g)).sum();
        [row(0), if self.on.n == 2 { row(1) } else { 0.0 }]
    }

    /// Adds it to the matrix's lower half and the right side.
    fn fold(&self, matrix: &mut [f64], right: &mut [f64]) {
        let line = &self.on.line;
        // Most push with nothing: a line of springs, or a clutch let go.
        for r in (0..self.on.n).filter(|&r| line.push[r] != 0.0) {
            for (&s, g) in self.shafts.iter().zip(self.gear[r]).take(self.many) {
                right[s] += g * line.push[r];
            }
        }
        for k in 0..line.n {
            let [a, b] = line.mix[k];
            let gear: [f64; ENDS] = if b == 0.0 {
                self.gear[0].map(|g| a * g)
            } else {
                core::array::from_fn(|s| a * self.gear[0][s] + b * self.gear[1][s])
            };
            let stiff = 1.0 / line.sigma[k];
            for (i, &row) in self.shafts.iter().enumerate().take(self.many) {
                let part = gear[i] * stiff;
                right[row] += part * line.rhs[k];
                for (&column, g) in self.shafts.iter().zip(gear).take(self.many).filter(|(c, _)| **c <= row) {
                    matrix[at(row, column)] += part * g;
                }
            }
        }
    }
}

/// The place of an entry of a lower half kept by rows, `column` no more than `row`.
const fn at(row: usize, column: usize) -> usize {
    row * (row + 1) / 2 + column
}

impl Shafts {
    /// Takes `shafts` over a step of `h` seconds under `rows`: their rates as the step ends in place of those it began with, and
    /// in `given`, which holds what each row did over the last step, what it did in this. The system is solved again for rows
    /// that changed sides `passes` times at most: whether they settled.
    pub fn step(
        &mut self,
        shafts: &mut [Shaft],
        (rows, given): (&[ShaftRow], &mut [Given]),
        h: f64,
        passes: usize,
    ) -> bool {
        let laws = |r: usize| rows.get(r).map_or_else(Law::default, |r| r.law);
        // An open clutch, a shift that stands, an epicyclic's brake let go: most of a gearbox's rows hold nothing.
        let idle = |r: usize| rows.get(r).is_some_and(|r| r.law.holds_nothing());
        let mut ran = 0;
        self.idle.clear();
        for of in Stand::pairs(rows.len(), |i| rows.get(i)?.partner) {
            let its = &of.0[..of.1];
            if its.iter().any(|&r| idle(r)) {
                self.idle.extend(its);
                continue;
            }
            if ran == self.ties.len() {
                self.ties.push(Tie::default());
            }
            let tie = &mut self.ties[ran];
            ran += 1;
            tie.renew(of, rows, shafts.len());
            let moves = tie.sums(|s, g| g * g / shafts[s].inertia);
            let rates = tie.sums(|s, g| g * shafts[s].rate);
            tie.on.start(&laws, given, (moves.map(|m| [m; 2]), rates));
        }
        self.ties.truncate(ran);
        for &r in &self.idle {
            if let Some(g) = given.get_mut(r) {
                g.impulse = 0.0;
            }
        }
        let (mut again, mut settled) = (0, false);
        for pass in 1..=passes.max(1) {
            self.lay(shafts, h);
            self.solve();
            let share = if pass == 1 { 1.0 } else { self.search(shafts, h) };
            let fixed = pass > TOGETHER;
            let (mut changed, right) = (false, &self.right);
            for tie in &mut self.ties {
                let rates = tie.sums(|s, g| g * right[s]);
                changed |= tie.on.check(&laws, given, (rates, share, fixed));
            }
            if pass == 1 {
                self.trial.clone_from(right);
            } else {
                self.trial.iter_mut().zip(right).for_each(|(t, u)| *t += share * (u - *t));
            }
            if !changed && fixed && again < AGAIN {
                again += 1;
                for tie in &mut self.ties {
                    changed |= tie.on.rebound(&laws, given);
                }
            }
            if !changed {
                settled = true;
                break;
            }
            if pass == passes {
                // They ran out before they settled: what they got down to.
                self.right.clone_from(&self.trial);
            }
        }
        for (s, &rate) in shafts.iter_mut().zip(&self.right) {
            s.rate = rate;
        }
        for &r in &self.idle {
            if let Some((row, g)) = rows.get(r).zip(given.get_mut(r)) {
                let rate =
                    row.ends.iter().flatten().filter(|e| e.0 < shafts.len()).map(|&(s, gear)| gear * shafts[s].rate);
                *g = Given {
                    impulse: if row.partner.is_some() { 0.0 } else { row.law.least },
                    rate: rate.sum(),
                    bound: true,
                };
            }
        }
        settled
    }

    /// The matrix and the right side as the rows' lines are laid.
    fn lay(&mut self, shafts: &[Shaft], h: f64) {
        self.matrix.clear();
        self.matrix.resize(at(shafts.len(), 0), 0.0);
        self.right.clear();
        self.right.extend(shafts.iter().map(|s| (s.inertia - s.drags(h)[0]) * s.rate + h * s.effort));
        for (i, s) in shafts.iter().enumerate() {
            self.matrix[at(i, i)] = s.inertia + s.drags(h)[1];
        }
        for tie in &self.ties {
            tie.fold(&mut self.matrix, &mut self.right);
        }
    }

    /// How far to go to the rates the last pass found ([`least`]).
    fn search(&self, shafts: &[Shaft], h: f64) -> f64 {
        let each = shafts.iter().zip(self.right.iter().zip(&self.trial));
        let mass = each.map(|(s, (u, t))| (s.inertia + s.drags(h)[1]) * (u - t) * (u - t)).sum();
        least(mass, |a| {
            let each = self.ties.iter().map(|tie| tie.on.along(tie.sums(|s, g| g * self.right[s]), a));
            each.fold([0.0; 2], |s, [x, y]| [s[0] + x, s[1] + y])
        })
    }

    /// Solves the matrix for the right side in place, by Cholesky's factors.
    fn solve(&mut self) {
        let Self { matrix, right, .. } = self;
        let n = right.len();
        for i in 0..n {
            let (above, row) = matrix.split_at_mut(at(i, 0));
            let row = &mut row[..=i];
            for j in 0..i {
                let of = &above[at(j, 0)..=at(j, j)];
                let done: f64 = row.iter().zip(of).take(j).map(|(a, b)| a * b).sum();
                row[j] = (row[j] - done) / of[j];
            }
            let done: f64 = row.iter().take(i).map(|a| a * a).sum();
            row[i] = det::sqrt(row[i] - done);
            let done: f64 = row.iter().zip(right.iter()).take(i).map(|(a, b)| a * b).sum();
            right[i] = (right[i] - done) / row[i];
        }
        for i in (0..n).rev() {
            right[i] /= matrix[at(i, i)];
            let x = right[i];
            for j in 0..i {
                right[j] -= matrix[at(i, j)] * x;
            }
        }
    }
}

#[cfg(test)]
mod tests;
