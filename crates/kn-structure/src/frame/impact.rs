//! What a frame offers an impact at a point: its local stiffness `k_s` there, between the point and the group's
//! supports, and its modal mass `m_s`, the share of its mass that moves with the point. With an impactor's effective
//! mass `m` closing at `v`, the energy-equivalent static load is `F = k_s δ`, `δ = m v / √((m + m_s) k_s)`: the
//! impactor's energy, less what the momentum shared with the structure's mass keeps as motion, stored in the spring
//! `k_s` (Gere & Goodno, *Mechanics of Materials*, 8th ed., 2013, §2.8, with the shared-momentum correction of
//! Timoshenko & Goodier, *Theory of Elasticity*, 3rd ed., 1970, art. 132). It does not depend on the step a solver took
//! to stop the impactor, as its impulse over the step does (`docs/design/damage-wear-structure.md` §7.2, #59).
//!
//! **The stiffness.** A unit load at the point, along the impact's normal, is held by reactions at the supports, each
//! along its own direction: the reactions balance the load's force and moment, and the supports, which hold, move
//! with one rigid motion of the group, so the frame's own deformation, read at each support along its direction, is
//! that rigid motion's (`r` reactions, 3 + 3 rigid unknowns; `r` compatibility and 6 balance equations). Every load and
//! every displacement is read through [`Frame::spread`] and its work conjugate, as the checks put loads on the frame.
//! The load's deflection past the supports' rigid motion is `1 / k_s`.
//!
//! **The mass.** `m_s = Σ m_i |w_i|² / δ²`, `w_i` each node's deflection past the rigid motion and `δ` the point's:
//! Rayleigh's lumped mass with the static deflection shape (Clough & Penzien, *Dynamics of Structures*, 2nd ed., 1993,
//! §8.2): 17/35 of a simply supported beam's mass at its middle.

use kn_math::DVec3;

use super::{Frame, Load, Scratch};

/// A frame's local stiffness and modal mass at an impact point ([`Frame::impact`]).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Impact {
    /// The local stiffness `k_s`, N/m.
    pub stiffness: f64,
    /// The modal mass `m_s`, kg.
    pub mass: f64,
    /// Each support's reaction to a unit load at the point, along its direction, in the order given: the supports' share
    /// of a static load there.
    pub reactions: Vec<f64>,
}

impl Impact {
    /// The energy-equivalent static load (N) of an impactor of effective mass `m` (kg) closing at `v` (m/s):
    /// `m v √(k_s / (m + m_s))`.
    #[must_use]
    pub fn load(&self, m: f64, v: f64) -> f64 {
        let total = m + self.mass;
        if total <= 0.0 || self.stiffness <= 0.0 {
            return 0.0;
        }
        m * v * (self.stiffness / total).sqrt()
    }
}

/// The largest pivot, its rows scaled to a largest entry of one, taken as zero: the supports leave that unknown free
/// (a rigid motion nothing resists).
const RANK: f64 = 1e-10;

impl Frame {
    /// The frame's local stiffness and modal mass at `at` along `dir` (group frame), held at `supports` (each a point
    /// and the direction it holds along, group frame); `None` when the supports cannot hold a load there (it moves the
    /// group as a mechanism) or the frame has no stiffness. A support with no direction holds nothing. See the module
    /// documentation.
    #[must_use]
    pub fn impact(&self, at: DVec3, dir: DVec3, supports: &[(DVec3, DVec3)], scratch: &mut Scratch) -> Option<Impact> {
        let n = dir.normalize_or_zero();
        if n == DVec3::ZERO {
            return None;
        }
        let points: Vec<(DVec3, DVec3)> =
            core::iter::once((at, n)).chain(supports.iter().map(|&(p, d)| (p, d.normalize_or_zero()))).collect();
        let units: Vec<Vec<Load>> = points
            .iter()
            .map(|&(p, d)| {
                let mut out = Vec::new();
                self.spread(p, d, DVec3::ZERO, &mut out);
                out
            })
            .collect();
        let shapes = self.displacements(&units, scratch)?;
        let reactions = self.reactions(&points, &units, &shapes)?;
        if !holds(&points, &reactions.r) {
            return None;
        }
        // The deflection field past the supports' rigid motion: the unit load's and each reaction's, less the motion.
        let (a, theta) = (reactions.rigid.0, reactions.rigid.1);
        let field: Vec<(DVec3, DVec3)> = (0..self.nodes.len())
            .map(|k| {
                let x = self.node_at(k);
                let (mut u, mut t) = shapes.first().and_then(|s| s.get(k)).copied().unwrap_or_default();
                for (r, s) in reactions.r.iter().zip(shapes.iter().skip(1)) {
                    let (us, ts) = s.get(k).copied().unwrap_or_default();
                    u += us * *r;
                    t += ts * *r;
                }
                (u - a - theta.cross(x), t - theta)
            })
            .collect();
        let delta = units.first().map_or(0.0, |l| work(l, &field));
        if delta <= 0.0 || !delta.is_finite() {
            return None;
        }
        let moved: f64 =
            self.nodes.iter().zip(&field).map(|(node, (w, _))| node.mass.value() * w.length_squared()).sum();
        Some(Impact { stiffness: 1.0 / delta, mass: moved / (delta * delta), reactions: reactions.r })
    }

    /// Each node's displacement and rotation under each of `cases`, node 0 held, the inertia relief of each case
    /// added (with no gravity or turning: superposed into a balanced load, the reliefs cancel).
    pub(super) fn displacements(&self, cases: &[Vec<Load>], scratch: &mut Scratch) -> Option<Vec<Vec<(DVec3, DVec3)>>> {
        let lu = self.lu.as_ref()?;
        let (rhs, y) = &mut scratch.one;
        let mut out = Vec::with_capacity(cases.len());
        for loads in cases {
            rhs.clear();
            rhs.resize(6 * self.nodes.len().saturating_sub(1), [0.0; 1]);
            self.load(loads, (DVec3::ZERO, DVec3::ZERO), 0, rhs);
            lu.solve_block(rhs, y);
            let read = |k: usize| -> f64 { rhs.get(k).map_or(0.0, |r| r[0]) };
            let node = |i: usize| -> (DVec3, DVec3) {
                let Some(k) = super::first(i) else { return (DVec3::ZERO, DVec3::ZERO) };
                (DVec3::new(read(k), read(k + 1), read(k + 2)), DVec3::new(read(k + 3), read(k + 4), read(k + 5)))
            };
            out.push((0..self.nodes.len()).map(node).collect());
        }
        Some(out)
    }
}

/// The share of a unit load the supports may leave unbalanced, its remainder taken by the group's inertia relief: a
/// contact's normal tilted a few thousandths from its supports' (friction holds that), not a blow along a line nothing
/// holds.
const UNHELD: f64 = 0.05;

/// Whether the reactions `r` at `points` past the first balance a unit load at the first along its direction, within
/// [`UNHELD`] of it in force and of its moment about the farthest support in moment.
fn holds(points: &[(DVec3, DVec3)], r: &[f64]) -> bool {
    let Some(&(at, n)) = points.first() else { return false };
    let reach = points.iter().map(|(p, _)| (*p - at).length()).fold(0.0, f64::max);
    let (mut force, mut moment) = (n, DVec3::ZERO);
    for (&(p, d), r) in points.iter().skip(1).zip(r) {
        force += d * *r;
        moment += (p - at).cross(d * *r);
    }
    force.length() <= UNHELD && moment.length() <= UNHELD * reach.max(f64::MIN_POSITIVE)
}

/// The work of `loads` through `field`: the displacement they are conjugate to.
fn work(loads: &[Load], field: &[(DVec3, DVec3)]) -> f64 {
    loads.iter().map(|l| field.get(l.node).map_or(0.0, |(u, t)| l.force.dot(*u) + l.moment.dot(*t))).sum()
}

/// The supports' reactions to a unit load and the rigid motion they move with.
struct Reactions {
    r: Vec<f64>,
    rigid: (DVec3, DVec3),
}

impl Frame {
    /// The reactions at `points` past the first (the load's), and the rigid motion, from the balance and
    /// compatibility equations (module documentation); `None` if the supports cannot hold the load.
    fn reactions(
        &self,
        points: &[(DVec3, DVec3)],
        units: &[Vec<Load>],
        shapes: &[Vec<(DVec3, DVec3)>],
    ) -> Option<Reactions> {
        let s = points.len().saturating_sub(1);
        let size = s + 6;
        // Unknowns: the reactions, then a (3) and θ (3). Rows: force and moment balance, then each support's.
        let mut m = vec![0.0; size * size];
        let mut b = vec![0.0; size];
        let mut set = |row: usize, col: usize, v: f64| {
            if let Some(e) = m.get_mut(row * size + col) {
                *e = v;
            }
        };
        let (load_at, load_n) = points.first().copied().unwrap_or_default();
        let moment = load_at.cross(load_n);
        for (i, &(p, d)) in points.iter().skip(1).enumerate() {
            let turn = p.cross(d);
            for c in 0..3 {
                set(c, i, d[c]);
                set(3 + c, i, turn[c]);
            }
        }
        for c in 0..3 {
            if let Some(v) = b.get_mut(c) {
                *v = -load_n[c];
            }
            if let Some(v) = b.get_mut(3 + c) {
                *v = -moment[c];
            }
        }
        for (i, (&(p, d), unit)) in points.iter().zip(units).skip(1).enumerate() {
            let row = 6 + i;
            // Its deflection under the load and each reaction, less the rigid motion's `a · d + θ · (p × d)`.
            for (j, shape) in shapes.iter().skip(1).enumerate() {
                set(row, j, work(unit, shape));
            }
            let turn = p.cross(d);
            for c in 0..3 {
                set(row, s + c, -d[c]);
                set(row, s + 3 + c, -turn[c]);
            }
            if let Some(v) = b.get_mut(row) {
                *v = -shapes.first().map_or(0.0, |shape| work(unit, shape));
            }
        }
        // Scaled by blocks: the force balance's rows together and the moment balance's together, so a direction nearly
        // nothing holds (a normal tilted a thousandth) is not given a row's full weight; each support's row alone.
        let blocks = [(0..3), (3..6)].into_iter().chain((6..size).map(|r| r..r + 1));
        for rows in blocks {
            let big = rows
                .clone()
                .flat_map(|r| (0..size).map(move |c| r * size + c))
                .map(|k| m.get(k).map_or(0.0, |v| v.abs()))
                .fold(0.0, f64::max);
            if big > 0.0 {
                for r in rows {
                    (0..size).for_each(|c| {
                        if let Some(v) = m.get_mut(r * size + c) {
                            *v /= big;
                        }
                    });
                    if let Some(v) = b.get_mut(r) {
                        *v /= big;
                    }
                }
            }
        }
        let x = solve_dense(&mut m, &mut b, size)?;
        let get = |k: usize| x.get(k).copied().unwrap_or(0.0);
        Some(Reactions {
            r: (0..s).map(get).collect(),
            rigid: (DVec3::new(get(s), get(s + 1), get(s + 2)), DVec3::new(get(s + 3), get(s + 4), get(s + 5))),
        })
    }
}

/// `m x = b` (`m` row-major, `size` square, its rows scaled by the caller) by Gaussian elimination with complete
/// pivoting (Golub & Van Loan, *Matrix Computations*, 4th ed., 2013, §3.4.8). Unknowns no row determines (their pivots
/// under [`RANK`]) are zero, and rows left over have no say: the caller checks what they asked ([`Frame::impact`]'s
/// balance). `None` if the answer is not finite.
fn solve_dense(m: &mut [f64], b: &mut [f64], size: usize) -> Option<Vec<f64>> {
    let at = |m: &[f64], r: usize, c: usize| m.get(r * size + c).copied().unwrap_or(0.0);
    let mut cols: Vec<usize> = (0..size).collect();
    let mut rank = 0;
    while rank < size {
        let mut best = (rank, rank, 0.0);
        for r in rank..size {
            for c in rank..size {
                let v = at(m, r, c).abs();
                if v > best.2 {
                    best = (r, c, v);
                }
            }
        }
        if best.2 <= RANK {
            break;
        }
        swap_rows(m, b, size, rank, best.0);
        swap_cols(m, size, rank, best.1);
        cols.swap(rank, best.1);
        let pivot = at(m, rank, rank);
        for r in rank + 1..size {
            let f = at(m, r, rank) / pivot;
            if f == 0.0 {
                continue;
            }
            for c in rank..size {
                let v = at(m, rank, c);
                if let Some(e) = m.get_mut(r * size + c) {
                    *e -= f * v;
                }
            }
            let v = b.get(rank).copied().unwrap_or(0.0);
            if let Some(e) = b.get_mut(r) {
                *e -= f * v;
            }
        }
        rank += 1;
    }
    let mut y = vec![0.0; size];
    for r in (0..rank).rev() {
        let tail: f64 = (r + 1..rank).map(|c| at(m, r, c) * y.get(c).copied().unwrap_or(0.0)).sum();
        if let Some(v) = y.get_mut(r) {
            *v = (b.get(r).copied().unwrap_or(0.0) - tail) / at(m, r, r);
        }
    }
    let mut x = vec![0.0; size];
    for (k, &c) in cols.iter().enumerate() {
        if let Some(v) = x.get_mut(c) {
            *v = y.get(k).copied().unwrap_or(0.0);
        }
    }
    x.iter().all(|v| v.is_finite()).then_some(x)
}

/// Rows `a` and `b` of `m` and `rhs` swapped.
fn swap_rows(m: &mut [f64], rhs: &mut [f64], size: usize, a: usize, b: usize) {
    if a == b {
        return;
    }
    for c in 0..size {
        m.swap(a * size + c, b * size + c);
    }
    rhs.swap(a, b);
}

/// Columns `a` and `b` of `m` swapped.
fn swap_cols(m: &mut [f64], size: usize, a: usize, b: usize) {
    if a == b {
        return;
    }
    for r in 0..size {
        m.swap(r * size + a, r * size + b);
    }
}
