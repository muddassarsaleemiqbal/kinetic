//! A block's sliding pairs all at once, where turning them one pass after another does not settle (`series::within_ellipses`,
//! decisions §974).
//!
//! A block with friction ellipses is still the convex problem `min f(x) = ½ xᵀ M x + baseᵀ x` of `fallback.rs`, over its rows'
//! boxes and its pairs' ellipses: at its minimum each pair sticks inside its ellipse with no slip, or slides on it with its force
//! against its slip, which is Coulomb's law (Moreau 1988; Jean and Moreau, *Comput. Methods Appl. Mech. Engrg.* 177, 1999). It is
//! taken there as `fallback.rs` takes a block of boxes, by rounds of sweeps, which find who sticks, who slides and which rows are at
//! their bounds, and one step for all the rest together, cut back until `f` falls (Moré and Toraldo 1991). In that step a sliding
//! pair has one unknown, how far its force turns round its ellipse, whose curvature `−g · u` (`g` its slip and `u` its force, both
//! in the axes that make the ellipse a circle) stands on the step's diagonal: Newton's method on the circle.
//!
//! **When it has settled.** Rows that repeat one another (the two sides of a track's shoes on one hull) can trade force for ever
//! without moving anything, so the forces need not stand still: an excavator turning with both its tracks sliding moved them for
//! 256 proximal steps and 16 rounds of its caps, 0.7 s a solve. What they do does: the rounds end once the last one's change `Δ`
//! did next to no work, `Δᵀ M Δ`, against the block's own, which a trade of forces leaves nought.

use super::Terms;
use crate::dense::{DEPENDENT, SOFT, at, solve_symmetric};

/// The most rounds.
const ROUNDS: usize = 64;
/// The sweeps each starts with.
const SWEEPS: usize = 2;
/// The most times a round's step is halved.
const HALVINGS: usize = 12;
/// A round whose change works under this share of the block's own work, `|xᵀ base|`, settles it.
const SETTLED: f64 = 1e-16;
/// A pair's force within this share of its ellipse stands on it.
const ON: f64 = 1e-12;

/// A pair: its two rows' places in the block and its ellipse's semi-axes, both over nothing.
pub(crate) type Pair = (usize, usize, f64, f64);

/// What a row is.
#[derive(Clone, Copy)]
enum Role {
    /// A row in its box.
    Alone,
    /// A pair's first row.
    First(Pair),
    /// Its second, taken with its first.
    Second,
}

/// The problem.
struct Problem<'a> {
    m: &'a [f64],
    base: &'a [f64],
    terms: &'a [Terms],
    /// Each row's diagonal with its bodies free, for finding dependent rows.
    alone: &'a [f64],
    roles: Vec<Role>,
}

fn get(v: &[f64], k: usize) -> f64 {
    v.get(k).copied().unwrap_or(0.0)
}

fn set(v: &mut [f64], k: usize, value: f64) {
    if let Some(slot) = v.get_mut(k) {
        *slot = value;
    }
}

/// A point of a unit circle's plane brought back into the circle.
fn within([p, q]: [f64; 2]) -> [f64; 2] {
    let n = kn_math::det::hypot(p, q);
    if n > 1.0 { [p / n, q / n] } else { [p, q] }
}

/// The block's impulses, each pair of `pairs` within its ellipse and every other row within its bounds in `terms`, from `start`.
/// An ellipse stands about the middle of its rows' bounds, so a pair's impulses are solved for from there.
pub(super) fn settle(
    (m, base): (&[f64], &[f64]),
    (terms, alone): (&[Terms], &[f64]),
    pairs: &[Pair],
    start: &[f64],
) -> Vec<f64> {
    let mut roles = vec![Role::Alone; base.len()];
    for &pair in pairs {
        for (k, role) in [(pair.0, Role::First(pair)), (pair.1, Role::Second)] {
            if let Some(slot) = roles.get_mut(k) {
                *slot = role;
            }
        }
    }
    let mut about = vec![0.0; base.len()];
    for k in pairs.iter().flat_map(|&(i, j, ..)| [i, j]) {
        set(&mut about, k, terms.get(k).map_or(0.0, crate::series::middle));
    }
    if about.iter().all(|&c| c == 0.0) {
        return Problem { m, base, terms, alone, roles }.solve(start);
    }
    let base: Vec<f64> = base
        .iter()
        .zip(m.chunks_exact(base.len().max(1)))
        .map(|(b, row)| b + row.iter().zip(&about).map(|(m, c)| m * c).sum::<f64>())
        .collect();
    let start: Vec<f64> = start.iter().zip(&about).map(|(x, c)| x - c).collect();
    let x = Problem { m, base: &base, terms, alone, roles }.solve(&start);
    x.iter().zip(&about).map(|(x, c)| x + c).collect()
}

impl Problem<'_> {
    fn solve(&self, start: &[f64]) -> Vec<f64> {
        let mut x = self.project(start);
        let mut w = self.slips(&x);
        for _ in 0..ROUNDS {
            kn_body::profile::count("slides: whole", 1);
            let (was, had) = (x.clone(), w);
            for _ in 0..SWEEPS {
                self.sweep(&mut x);
            }
            self.step(&mut x);
            w = self.slips(&x);
            let did: f64 = x.iter().zip(&was).zip(w.iter().zip(&had)).map(|((x, y), (w, v))| (x - y) * (w - v)).sum();
            let work: f64 = x.iter().zip(self.base).map(|(x, b)| x * b).sum();
            if did.abs() <= SETTLED * work.abs() {
                break;
            }
        }
        x
    }

    /// `base + M x`: each row's rate, a pair's slip.
    fn slip(&self, x: &[f64], i: usize) -> f64 {
        let n = self.base.len();
        let row = self.m.get(i * n..(i + 1) * n).unwrap_or(&[]);
        get(self.base, i) + row.iter().zip(x).map(|(m, x)| m * x).sum::<f64>()
    }

    fn slips(&self, x: &[f64]) -> Vec<f64> {
        (0..x.len()).map(|i| self.slip(x, i)).collect()
    }

    /// The block's objective at `x`, its slips there `w`.
    fn objective(&self, x: &[f64], w: &[f64]) -> f64 {
        0.5 * x.iter().zip(w).zip(self.base).map(|((x, w), b)| x * (w + b)).sum::<f64>()
    }

    /// `x` within its bounds and its ellipses.
    fn project(&self, x: &[f64]) -> Vec<f64> {
        let mut to = x.to_vec();
        for (i, (role, t)) in self.roles.iter().zip(self.terms).enumerate() {
            match *role {
                Role::Alone => set(&mut to, i, kn_math::det::clamp(get(x, i), t.lo, t.hi)),
                Role::First((_, j, a, b)) => {
                    let [p, q] = within([get(x, i) / a, get(x, j) / b]);
                    set(&mut to, i, a * p);
                    set(&mut to, j, b * q);
                }
                Role::Second => {}
            }
        }
        to
    }

    /// Each row in turn, and each pair, moved to the least `f` it can have with the rest as they are (a pair by the step its larger
    /// stiffness allows, which never raises `f`).
    fn sweep(&self, x: &mut [f64]) {
        let n = self.base.len();
        let entry = |i: usize, k: usize| at(self.m, n, i, k);
        for (i, (role, t)) in self.roles.iter().zip(self.terms).enumerate() {
            let w = self.slip(x, i);
            match *role {
                Role::Alone => {
                    let d = entry(i, i);
                    let to = kn_math::det::clamp(get(x, i) - w / d, t.lo, t.hi);
                    // One that its trees' own joints hold already is passed over, as `fallback.rs` does.
                    let held = d <= DEPENDENT * kn_math::det::max(get(self.alone, i), 0.0);
                    if !held && to.is_finite() {
                        set(x, i, to);
                    }
                }
                Role::First((_, j, a, b)) => {
                    let (aa, bb, ab) = (a * a * entry(i, i), b * b * entry(j, j), a * b * entry(i, j));
                    let most = 0.5 * (aa + bb) + kn_math::det::hypot(0.5 * (aa - bb), ab);
                    if most <= 0.0 || !most.is_finite() {
                        continue;
                    }
                    let v = self.slip(x, j);
                    let [p, q] = within([get(x, i) / a - a * w / most, get(x, j) / b - b * v / most]);
                    if p.is_finite() && q.is_finite() {
                        set(x, i, a * p);
                        set(x, j, b * q);
                    }
                }
                Role::Second => {}
            }
        }
    }

    /// The ways `x` may go from where it is, its slips there `w`: each a row, or two for a sliding pair's turn, with how fast they go
    /// and the curvature the ellipse adds.
    fn ways(&self, x: &[f64], w: &[f64]) -> Vec<Way> {
        let mut ways = Vec::new();
        for (i, (role, t)) in self.roles.iter().zip(self.terms).enumerate() {
            let (xi, wi) = (get(x, i), get(w, i));
            match *role {
                Role::Alone if t.lo < t.hi && (xi > t.lo || wi < 0.0) && (xi < t.hi || wi > 0.0) => {
                    ways.push(Way::row(i));
                }
                Role::First((_, j, a, b)) => {
                    let (p, q) = (xi / a, get(x, j) / b);
                    let inward = a * wi * p + b * get(w, j) * q;
                    if kn_math::det::hypot(p, q) >= 1.0 - ON && inward < 0.0 {
                        ways.push(Way { rows: [(i, -q * a), (j, p * b)], bend: -inward });
                    } else {
                        ways.push(Way::row(i));
                        ways.push(Way::row(j));
                    }
                }
                Role::Alone | Role::Second => {}
            }
        }
        ways
    }

    /// Moves `x` toward the least `f` over all that may move together, as far as lowers `f` within the bounds and ellipses: whole, or
    /// cut by halves. Leaves it where no part of the step does.
    fn step(&self, x: &mut Vec<f64>) {
        let n = self.base.len();
        let w = self.slips(x);
        let ways = self.ways(x, &w);
        let count = ways.len();
        let mut sub = Vec::with_capacity(count * count);
        for (r, one) in ways.iter().enumerate() {
            for (c, other) in ways.iter().enumerate() {
                let mut sum = if r == c { one.bend } else { 0.0 };
                for &(i, p) in &one.rows {
                    for &(k, q) in other.rows.iter().filter(|_| p != 0.0) {
                        sum += if q == 0.0 { 0.0 } else { p * q * at(self.m, n, i, k) };
                    }
                }
                sub.push(sum);
            }
        }
        let mut by: Vec<f64> = ways.iter().map(|o| -o.rows.iter().map(|&(i, p)| p * get(&w, i)).sum::<f64>()).collect();
        let soft = |o: &Way| o.rows.iter().any(|&(i, _)| get(self.alone, i) < 0.0);
        let own = |o: &Way| o.bend + o.rows.iter().map(|&(i, p)| p * p * get(self.alone, i)).sum::<f64>();
        let free: Vec<f64> = ways.iter().map(|o| if soft(o) { SOFT } else { own(o) }).collect();
        if count == 0 || !solve_symmetric(&mut sub, &mut by, &free, count) {
            return;
        }
        let was = self.objective(x, &w);
        let mut share = 1.0;
        for _ in 0..HALVINGS {
            let mut to = x.clone();
            for (o, d) in ways.iter().zip(&by) {
                for &(i, p) in o.rows.iter().filter(|r| r.1 != 0.0) {
                    let v = get(&to, i) + share * d * p;
                    set(&mut to, i, v);
                }
            }
            let to = self.project(&to);
            if self.objective(&to, &self.slips(&to)) < was {
                *x = to;
                return;
            }
            share *= 0.5;
        }
    }
}

/// A way the block's impulses may go together.
struct Way {
    /// The rows it moves and how fast; a row alone has a second that moves nothing.
    rows: [(usize, f64); 2],
    /// The curvature its ellipse adds.
    bend: f64,
}

impl Way {
    const fn row(i: usize) -> Self {
        Self { rows: [(i, 1.0), (i, 0.0)], bend: 0.0 }
    }
}

#[cfg(test)]
mod tests;
