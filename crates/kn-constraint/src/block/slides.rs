//! A block's sliding pairs all at once, where turning them one pass after another does not settle (`series::within_ellipses`,
//! decisions §974).
//!
//! A block with friction ellipses is still the convex problem `min f(x) = ½ xᵀ M x + baseᵀ x` of `fallback.rs`, over its rows'
//! boxes and its pairs' ellipses: at its minimum each pair sticks inside its ellipse with no slip, or slides on it with its force
//! against its slip, which is Coulomb's law (Moreau 1988; Jean and Moreau, *Comput. Methods Appl. Mech. Engrg.* 177, 1999). It is
//! taken there as `fallback.rs` takes a block of boxes, by rounds of sweeps, which find who sticks, who slides and which rows are at
//! their bounds, and one step for all the rest together, cut back until `f` falls (Moré and Toraldo 1991). In that step a sliding
//! pair has one unknown, how far its force turns round its ellipse, whose curvature `−g · u` (`g` its slip and `u` its force, both
//! in the axes that make the ellipse a circle) stands on the step's diagonal: Newton's method on the circle. A ball joint's friction is
//! three rows in a sphere (`ball.rs`): where it slides it has two, across its force, with that curvature on both.
//!
//! **When it has settled.** Rows that repeat one another (the two sides of a track's shoes on one hull) can trade force for ever
//! without moving anything, so the forces need not stand still: an excavator turning with both its tracks sliding moved them for
//! 256 proximal steps and 16 rounds of its caps, 0.7 s a solve. What they do does: the rounds end once the last one's change `Δ`
//! did next to no work, `Δᵀ M Δ`, against the block's own, which a trade of forces leaves nought.

use super::Terms;
use super::ball::length;
use crate::dense::{DEPENDENT, SOFT, at, dot, solve_symmetric};
use kn_math::DVec3;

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
    /// A ball's first row: its three, and the most they have together.
    Ball([usize; 3], f64),
    /// A pair's second row or a ball's other two, taken with its first.
    Taken,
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

/// Two directions across `f`, each of length one and across the other.
fn across(f: [f64; 3]) -> [[f64; 3]; 2] {
    let f = DVec3::from_array(f);
    let size = f.abs();
    // The axis that lies the least along it.
    let axis = if size.x <= size.y && size.x <= size.z {
        DVec3::X
    } else if size.y <= size.z {
        DVec3::Y
    } else {
        DVec3::Z
    };
    let unit = |v: DVec3| v * (1.0 / length(v.to_array()));
    let first = unit(f.cross(axis));
    [first.to_array(), unit(f.cross(first)).to_array()]
}

/// The block's impulses, each pair of `pairs` within its ellipse, each ball's three rows in its sphere and every other row within its bounds in `terms`, from `start`.
/// An ellipse stands about the middle of its rows' bounds, so a pair's impulses are solved for from there.
pub(super) fn settle(
    (m, base): (&[f64], &[f64]),
    (terms, alone): (&[Terms], &[f64]),
    (pairs, balls): (&[Pair], &[([usize; 3], f64)]),
    start: &[f64],
) -> Vec<f64> {
    let mut roles = vec![Role::Alone; base.len()];
    for &pair in pairs {
        for (k, role) in [(pair.0, Role::First(pair)), (pair.1, Role::Taken)] {
            if let Some(slot) = roles.get_mut(k) {
                *slot = role;
            }
        }
    }
    for &(rows @ [i, j, k], most) in balls {
        for (k, role) in [(i, Role::Ball(rows, most)), (j, Role::Taken), (k, Role::Taken)] {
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
            let (was, had) = (x.clone(), w.clone());
            for _ in 0..SWEEPS {
                self.sweep((&mut x, &mut w));
            }
            if self.step(&mut x, &mut w) {
                break;
            }
            let did: f64 = x.iter().zip(&was).zip(w.iter().zip(&had)).map(|((x, y), (w, v))| (x - y) * (w - v)).sum();
            if did.abs() <= SETTLED * self.work(&x) {
                break;
            }
        }
        x
    }

    /// Row `i` of `M`, its column too.
    fn row(&self, i: usize) -> &[f64] {
        let n = self.base.len();
        self.m.get(i * n..(i + 1) * n).unwrap_or(&[])
    }

    /// `base + M x`: each row's rate, a pair's slip.
    fn slips(&self, x: &[f64]) -> Vec<f64> {
        self.base.iter().enumerate().map(|(i, b)| b + dot(self.row(i), x)).collect()
    }

    /// Moves row `i`'s impulse to `to`, and the slips `w` with it.
    fn push(&self, (x, w): (&mut [f64], &mut [f64]), i: usize, to: f64) {
        let by = to - get(x, i);
        if by != 0.0 {
            set(x, i, to);
            for (w, a) in w.iter_mut().zip(self.row(i)) {
                *w += a * by;
            }
        }
    }

    /// What the impulses `x` do against the rates the block's rows start with: what a change of it is measured by.
    fn work(&self, x: &[f64]) -> f64 {
        dot(x, self.base).abs()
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
                Role::Ball(rows, most) => {
                    let f = rows.map(|k| get(x, k));
                    let far = length(f);
                    for (k, f) in rows.into_iter().zip(f).filter(|_| far > most) {
                        set(&mut to, k, f * (most / far));
                    }
                }
                Role::Taken => {}
            }
        }
        to
    }

    /// Each row in turn, and each pair, moved to the least `f` it can have with the rest as they are (a pair by the step its larger
    /// stiffness allows, which never raises `f`).
    fn sweep(&self, (x, slips): (&mut [f64], &mut [f64])) {
        let n = self.base.len();
        let entry = |i: usize, k: usize| at(self.m, n, i, k);
        for (i, (role, t)) in self.roles.iter().zip(self.terms).enumerate() {
            let w = get(slips, i);
            match *role {
                Role::Alone => {
                    let d = entry(i, i);
                    let to = kn_math::det::clamp(get(x, i) - w / d, t.lo, t.hi);
                    // One that its trees' own joints hold already is passed over, as `fallback.rs` does.
                    let held = d <= DEPENDENT * kn_math::det::max(get(self.alone, i), 0.0);
                    if !held && to.is_finite() {
                        self.push((x, slips), i, to);
                    }
                }
                Role::First((_, j, a, b)) => {
                    let (aa, bb, ab) = (a * a * entry(i, i), b * b * entry(j, j), a * b * entry(i, j));
                    let most = 0.5 * (aa + bb) + kn_math::det::hypot(0.5 * (aa - bb), ab);
                    if most <= 0.0 || !most.is_finite() {
                        continue;
                    }
                    let v = get(slips, j);
                    let [p, q] = within([get(x, i) / a - a * w / most, get(x, j) / b - b * v / most]);
                    if p.is_finite() && q.is_finite() {
                        self.push((x, slips), i, a * p);
                        self.push((x, slips), j, b * q);
                    }
                }
                Role::Ball(rows, most) => {
                    let stiff: f64 = rows.iter().map(|&k| entry(k, k)).sum();
                    let alone: f64 = rows.iter().map(|&k| kn_math::det::max(get(self.alone, k), 0.0)).sum();
                    let f = rows.map(|k| get(x, k) - get(slips, k) / stiff);
                    let far = length(f);
                    if stiff <= DEPENDENT * alone || !far.is_finite() {
                        continue;
                    }
                    let share = if far > most { most / far } else { 1.0 };
                    for (k, f) in rows.into_iter().zip(f) {
                        self.push((x, slips), k, share * f);
                    }
                }
                Role::Taken => {}
            }
        }
    }

    /// The ways `x` may go from where it is, its slips there `w`: each a row, two for a sliding pair's turn, or three for a sliding ball's, with how fast they go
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
                        ways.push(Way { rows: [(i, -q * a), (j, p * b), (j, 0.0)], count: 2, bend: -inward });
                    } else {
                        ways.push(Way::row(i));
                        ways.push(Way::row(j));
                    }
                }
                Role::Ball(rows, most) if most > 0.0 => {
                    let f = rows.map(|k| get(x, k) / most);
                    let inward: f64 = rows.iter().zip(f).map(|(&k, f)| get(w, k) * f).sum::<f64>() * most;
                    if length(f) >= 1.0 - ON && inward < 0.0 {
                        let [i, j, k] = rows;
                        for [p, q, r] in across(f) {
                            ways.push(Way {
                                rows: [(i, p * most), (j, q * most), (k, r * most)],
                                count: 3,
                                bend: -inward,
                            });
                        }
                    } else {
                        ways.extend(rows.map(Way::row));
                    }
                }
                Role::Alone | Role::Ball(..) | Role::Taken => {}
            }
        }
        ways
    }

    /// Moves `x` toward the least `f` over all that may move together, as far as lowers `f` within the bounds and ellipses: whole, or
    /// cut by halves. Leaves it where no part of the step does. `w`, the slips, goes with it. Whether it
    /// was there already: the whole step would take off nothing that shows beside the block's own work.
    fn step(&self, x: &mut Vec<f64>, w: &mut Vec<f64>) -> bool {
        let ways = self.ways(x, w);
        let count = ways.len();
        let mut sub = Vec::with_capacity(count * count);
        for (r, one) in ways.iter().enumerate() {
            for (c, other) in ways.iter().enumerate() {
                // Only the lower half is read.
                if c > r {
                    sub.push(0.0);
                    continue;
                }
                let mut sum = if r == c { one.bend } else { 0.0 };
                for &(i, p) in one.rows() {
                    let row = self.row(i);
                    for &(k, q) in other.rows() {
                        sum += p * q * get(row, k);
                    }
                }
                sub.push(sum);
            }
        }
        let against: Vec<f64> =
            ways.iter().map(|o| -o.rows().iter().map(|&(i, p)| p * get(w, i)).sum::<f64>()).collect();
        let mut by = against.clone();
        let soft = |o: &Way| o.rows().iter().any(|&(i, _)| get(self.alone, i) < 0.0);
        let own = |o: &Way| o.bend + o.rows().iter().map(|&(i, p)| p * p * get(self.alone, i)).sum::<f64>();
        let free: Vec<f64> = ways.iter().map(|o| if soft(o) { SOFT } else { own(o) }).collect();
        if count == 0 || !solve_symmetric(&mut sub, &mut by, &free, count) {
            *w = self.slips(x);
            return false;
        }
        // Twice what the step takes off `f` if nothing cuts it. Where that is nothing beside the block's own work, `x` is there: no part of
        // the step would show in `f`.
        let gain: f64 = by.iter().zip(&against).map(|(d, g)| d * g).sum();
        let least = SETTLED * self.work(x);
        if gain <= least {
            return true;
        }
        let mut share = 1.0;
        for _ in 0..HALVINGS {
            if share * gain <= least {
                break;
            }
            let mut to = x.clone();
            for (o, d) in ways.iter().zip(&by) {
                for &(i, p) in o.rows() {
                    let v = get(&to, i) + share * d * p;
                    set(&mut to, i, v);
                }
            }
            let to = self.project(&to);
            let slips = self.slips(&to);
            let change: f64 =
                to.iter().zip(x.iter()).zip(slips.iter().zip(w.iter())).map(|((a, b), (v, w))| (a - b) * (v + w)).sum();
            if change < 0.0 {
                (*x, *w) = (to, slips);
                return false;
            }
            share *= 0.5;
        }
        *w = self.slips(x);
        false
    }
}

/// A way the block's impulses may go together.
struct Way {
    /// The rows it moves and how fast, the first `count` of these.
    rows: [(usize, f64); 3],
    count: usize,
    /// The curvature its ellipse adds.
    bend: f64,
}

impl Way {
    const fn row(i: usize) -> Self {
        Self { rows: [(i, 1.0); 3], count: 1, bend: 0.0 }
    }

    fn rows(&self) -> &[(usize, f64)] {
        self.rows.get(..self.count).unwrap_or(&[])
    }
}

#[cfg(test)]
mod tests;
