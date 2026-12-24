//! External rows in the machine's system ([`crate::External`]).
//!
//! **One convex problem.** Each row's impulse is the slope of a convex function of its rate: along `J v + γ λ = b`
//! between its bounds, constant at them. So a step with them is still one convex minimisation (Moreau's maximal
//! dissipation; Acary and Brogliato, *Numerical Methods for Nonsmooth Dynamical Systems*, Springer 2008, ch. 10), and it
//! is solved by Newton's method on the active pieces, the way the solver already takes its stops and contacts: a pass
//! solves the system with each row on the piece it stood on, the check puts each on the piece its rate asks for, and
//! the pass is repeated while one moved (a primal-dual active-set method: Hintermüller, Ito and Kunisch, "The
//! primal-dual active set strategy as a semismooth Newton method", *SIAM J. Optim.* 13(3), 2002).
//!
//! **A pair on its ellipse.** Two rows that share a friction ellipse give the impulse of the ellipse nearest to the one
//! their springs ask, in the springs' own measure: `Γ λ + η E λ = b − u`, `λᵀ E λ = 1`. That is Coulomb's law with the
//! slip against the friction where the ellipse is a circle and at its normal elsewhere (the associated return mapping:
//! Simo and Hughes, *Computational Inelasticity*, 1998, §1.4). Its derivative has rank one, `W = w e eᵀ`, `e` along
//! the ellipse, so a sliding pair is one soft row along `e` beside a constant push.
//!
//! **Where it goes.** A unit (a row, or a pair) that moves one body is folded into that body's diagonal block as a
//! contact is, which costs the factorisation nothing; one that joins more is a row group of its own.
#![expect(
    clippy::indexing_slicing,
    reason = "a unit's rows, mixes and slots are arrays of two and six, indexed by counts below them"
)]

use kn_math::{DVec3, det};

use super::{OFF, Rows, dot6};
use crate::body::{Body, Member};
use crate::external::{External, Given, Side};
use crate::model::Kind;
use crate::rows::joint::{Frames, Joint};

/// A rigid row's give, as a share of what its impulse moves its bodies by were they free: it creeps by a millionth of
/// what it holds back, and its block stays well within what the factorisation's rounding takes.
const RIGID: f64 = 1e-6;
/// How near a pair's impulse must be to its ellipse's, as a share of the ellipse, for its line to stand.
const SETTLED: f64 = 1e-5;
/// How far a bound may move, as a share of itself, before the passes go again for it.
const MOVED: f64 = 1e-4;

/// Its velocities, by body.
type Velocities<'a> = &'a [(DVec3, DVec3)];

/// A unit's line this pass: soft rows, each a mix of its rows, and a constant push along each of its own.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Line {
    /// How many soft rows.
    n: usize,
    mix: [[f64; 2]; 2],
    sigma: [f64; 2],
    rhs: [f64; 2],
    /// The impulse each of its rows gives whatever its rate.
    push: [f64; 2],
}

impl Line {
    /// The impulses it gives at the rates `u`.
    fn at(&self, u: [f64; 2]) -> [f64; 2] {
        let mut out = self.push;
        for k in 0..self.n {
            let [a, b] = self.mix[k];
            let soft = (self.rhs[k] - a * u[0] - b * u[1]) / self.sigma[k];
            out[0] += a * soft;
            out[1] += b * soft;
        }
        out
    }
}

/// A row, or two sharing a friction ellipse, as the system takes them.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Unit {
    /// Its rows among the externals.
    rows: [usize; 2],
    n: usize,
    /// Its rows on the bodies they move, at this step's start.
    pub(crate) base: Rows,
    /// Its row group, where it joins more than one body.
    pub(crate) group: Option<usize>,
    /// Its give, each row's `γ`, no less than a rigid row's.
    soft: [f64; 2],
    /// The rate each row aims at.
    target: [f64; 2],
    /// How far a unit impulse along each row moves it, its bodies free, and its give.
    free: [f64; 2],
    /// Which piece each row stands on: at its lower bound, `−1`, its upper, `1`, or neither. A pair's first says
    /// whether it slides.
    piece: [i8; 2],
    line: Line,
}

/// A row's bounds at the rate `u`.
fn bounds(e: &External, u: f64, given: &[Given]) -> [f64; 2] {
    if let Some(g) = e.law.grip {
        let push = given.get(g.normal).map_or(0.0, |n| det::max(n.impulse, 0.0));
        let most = g.hold + g.mu * push;
        return [-most, most];
    }
    let wide = e.law.slope * u.abs();
    if wide == 0.0 {
        return [e.law.least, e.law.most];
    }
    // A friction that falls with its slip falls to nothing, not past it.
    [det::min(e.law.least - wide, 0.0), det::max(e.law.most + wide, 0.0)]
}

impl Unit {
    /// The units of `rows`: each pair once, every other row alone.
    pub(crate) fn all(rows: &[External]) -> Vec<Self> {
        let paired = |i: usize| {
            let p = rows.get(i)?.partner?;
            (p != i && rows.get(p)?.partner == Some(i)).then_some(p)
        };
        (0..rows.len())
            .filter_map(|i| match paired(i) {
                Some(p) if p < i => None,
                Some(p) => Some(([i, p], 2)),
                None => Some(([i, i], 1)),
            })
            .map(|(rows, n)| Self {
                rows,
                n,
                base: Rows::new(&[], n),
                group: None,
                soft: [0.0; 2],
                target: [0.0; 2],
                free: [0.0; 2],
                piece: [0; 2],
                line: Line::default(),
            })
            .collect()
    }

    /// How many rows it has.
    pub(crate) const fn count(&self) -> usize {
        self.n
    }

    /// The bodies its sides name, moving or not.
    pub(crate) fn named(&self, externals: &[External], members: &[Member], joints: Joints<'_>) -> Vec<usize> {
        let mut out = Vec::new();
        for e in self.rows.iter().take(self.n).filter_map(|&i| externals.get(i)) {
            for side in e.sides.iter().flatten() {
                match *side {
                    Side::Body { body, .. } => out.extend(members.get(body).map(|m| m.group)),
                    Side::Joint { joint, .. } => {
                        out.extend(joints.get(joint).into_iter().flat_map(|(j, _)| [j.a, j.b]))
                    }
                }
            }
        }
        out
    }

    /// Its rows where the bodies stand as the step begins, and the line each starts the step on.
    pub(crate) fn begin(
        &mut self,
        (externals, given): (&[External], &[Given]),
        (bodies, members): (&[Body], &[Member]),
        (joints, frames): (Joints<'_>, &[Frames]),
    ) {
        self.base.clear();
        for r in 0..self.n {
            let Some(e) = externals.get(self.rows[r]) else { continue };
            for side in e.sides.iter().flatten() {
                match *side {
                    Side::Body { body, force, moment } => {
                        let Some(m) = members.get(body) else { continue };
                        let lever = bodies.get(m.group).map_or(DVec3::ZERO, |b| b.q * m.at);
                        self.base.add(r, m.group, force, lever.cross(force) + moment);
                    }
                    Side::Joint { joint, effort } => {
                        let Some((j, f)) = joints.get(joint).and_then(|(j, at)| Some((j, frames.get(at)?))) else {
                            continue;
                        };
                        let along = f.axis() * effort.x;
                        let (force, a, b) = match j.kind {
                            Kind::Hinge => (DVec3::ZERO, along, along),
                            Kind::Slider => (along, f.ra.cross(along), f.rb.cross(along)),
                            Kind::Ball => (DVec3::ZERO, effort, effort),
                            Kind::Fixed => continue,
                        };
                        self.base.add(r, j.a, -force, -a);
                        self.base.add(r, j.b, force, b);
                    }
                }
            }
            let moves = self.moves(r, bodies);
            self.soft[r] = det::max(e.law.soft, RIGID * moves);
            self.free[r] = moves + self.soft[r];
            // What a rigid row gives for the impulse it gave last is aimed off beforehand, so that one under a steady load
            // does not creep (the augmented Lagrangian's step: Hestenes, "Multiplier and gradient methods", *J. Optim. Theory
            // Appl.* 4(5), 1969).
            let was = given.get(self.rows[r]).map_or(0.0, |g| g.impulse);
            self.target[r] = e.law.target + (self.soft[r] - e.law.soft) * was;
        }
        let was = given.get(self.rows[0]).copied().unwrap_or_default();
        let u = self.rates(|i| bodies.get(i).map(|b| (b.v, b.w)));
        // At the bound nearer to what it gave: a spring that only pulls stands at its upper, nought, when it gives nothing. A row
        // that has none any more, a clutch slipping by oil alone where its plates were let go, stands at neither.
        let [lower, upper] =
            externals.get(self.rows[0]).map_or([0.0; 2], |e| bounds(e, u[0], given).map(|b| (was.impulse - b).abs()));
        self.piece[0] = match (was.bound && (self.n == 2 || det::min(lower, upper).is_finite()), self.n) {
            (false, _) => 0,
            (true, 1) if lower < upper || lower == upper && was.impulse <= 0.0 => -1,
            (true, _) => 1,
        };
        self.line = self.on_piece(externals, u, given);
    }

    /// How far a unit impulse along row `r` moves it, were its bodies free.
    fn moves(&self, r: usize, bodies: &[Body]) -> f64 {
        let slots = self.base.jac[r].iter().zip(&self.base.bodies).take(self.base.nb);
        let each = slots.filter_map(|(j, &i)| {
            let b = bodies.get(i)?;
            let (lin, ang) = (DVec3::new(j[0], j[1], j[2]), DVec3::new(j[3], j[4], j[5]));
            Some(lin.length_squared() / b.total_mass() + ang.dot(b.world_inv_inertia().mul_vec(ang)))
        });
        each.sum()
    }

    /// Its rows' rates at the velocities `vel`.
    fn rates(&self, vel: impl Fn(usize) -> Option<(DVec3, DVec3)>) -> [f64; 2] {
        [0, 1].map(|r| {
            if r >= self.n {
                return 0.0;
            }
            let slots = self.base.jac[r].iter().zip(&self.base.bodies).take(self.base.nb);
            slots.filter_map(|(j, &i)| vel(i).map(|(v, w)| dot6(j, v, w))).sum()
        })
    }

    /// The line of the piece it stands on, at the rates `u`.
    fn on_piece(&self, externals: &[External], u: [f64; 2], given: &[Given]) -> Line {
        let law = |r: usize| externals.get(self.rows[r]).copied().unwrap_or_default();
        let mut line = Line::default();
        if self.n == 2 {
            let axes = [0, 1].map(|r| bounds(&law(r), u[r], given)[1]);
            if axes.iter().all(|&a| a > 0.0) {
                if self.piece[0] == 0 {
                    line.n = 2;
                    line.mix = [[1.0, 0.0], [0.0, 1.0]];
                    line.sigma = self.soft;
                    line.rhs = self.target;
                    return line;
                }
                return self.along_ellipse(axes, u);
            }
        }
        if self.n == 2 {
            // A pair one of whose axes is nothing gives nothing.
            return line;
        }
        let e = law(0);
        let [lo, hi] = bounds(&e, u[0], given);
        if self.piece[0] == 0 && lo < hi {
            line.n = 1;
            line.mix[0] = [1.0, 0.0];
            line.sigma[0] = self.soft[0];
            line.rhs[0] = self.target[0];
        } else {
            line.push[0] = if self.piece[0] < 0 || lo >= hi { lo } else { hi };
        }
        line
    }

    /// The impulse on the ellipse of semi-axes `axes` nearest to what its springs ask at the rates `u`, and how it
    /// goes on along it (module documentation).
    fn along_ellipse(&self, axes: [f64; 2], u: [f64; 2]) -> Line {
        let inv = axes.map(|a| 1.0 / (a * a));
        let asked = [0, 1].map(|r| self.target[r] - u[r]);
        let on = |eta: f64| [0, 1].map(|r| asked[r] / (self.soft[r] + eta * inv[r]));
        let size = |l: [f64; 2]| det::sqrt(l[0] * l[0] * inv[0] + l[1] * l[1] * inv[1]);
        // `1 / size` is concave and nearly straight in `η` (Moré and Sorensen, "Computing a trust region step", *SIAM
        // J. Sci. Stat. Comput.* 4(3), 1983), so Newton's method on it comes from below and settles in a few turns.
        let mut eta = 0.0;
        for _ in 0..32 {
            let l = on(eta);
            let s = size(l);
            if s <= 1.0 + 1e-14 {
                break;
            }
            let fall: f64 = (0..2).map(|r| l[r] * l[r] * inv[r] * inv[r] / (self.soft[r] + eta * inv[r])).sum();
            eta += (s - 1.0) * s * s / fall;
        }
        let at = on(eta);
        let [p, q] = [0, 1].map(|r| 1.0 / (self.soft[r] + eta * inv[r]));
        let [n0, n1] = [at[0] * inv[0], at[1] * inv[1]];
        let across = p * n0 * n0 + q * n1 * n1;
        let mut line = Line { push: at, ..Line::default() };
        let stiff = p * q / across;
        if stiff > 0.0 && stiff.is_finite() {
            // `e = (n₁, −n₀)`, made of unit length, its stiffness with it.
            let long = det::hypot(n0, n1);
            let e = [n1 / long, -n0 / long];
            line.n = 1;
            line.mix[0] = e;
            line.sigma[0] = 1.0 / (stiff * long * long);
            line.rhs[0] = e[0] * u[0] + e[1] * u[1];
        }
        line
    }

    /// What it gave at the velocities the last pass found, and the piece each row's rate now asks for. Whether its line
    /// changed.
    pub(crate) fn check(&mut self, externals: &[External], given: &mut [Given], vel: Velocities<'_>) -> bool {
        let u = self.rates(|i| vel.get(i).copied());
        let gave = self.line.at(u);
        let law = |r: usize| externals.get(self.rows[r]).copied().unwrap_or_default();
        let limits = [0, 1].map(|r| bounds(&law(r), u[r], given));
        let was = self.piece;
        // What its rate asks beside what it gave, by how its bodies move at the least: a row that brought its bodies past
        // where they should stop asks for a little less than its bound, not for the bound the other way.
        let asks = |r: usize| gave[r] + (self.target[r] - u[r] - self.soft[r] * gave[r]) / self.free[r];
        if self.n == 2 {
            let share = |l: [f64; 2]| det::hypot(l[0] / limits[0][1], l[1] / limits[1][1]);
            let empty = limits.iter().any(|&[_, a]| a <= 0.0);
            self.piece[0] = i8::from(empty || share([asks(0), asks(1)]) > 1.0);
        } else {
            let ([lo, hi], ask) = (limits[0], asks(0));
            self.piece[0] = if ask < lo { -1 } else { i8::from(ask > hi) };
        }
        for r in 0..self.n {
            if let Some(g) = given.get_mut(self.rows[r]) {
                *g = Given { impulse: gave[r], rate: u[r], bound: self.piece[0] != 0 };
            }
        }
        let line = self.on_piece(externals, u, given);
        let next = line.at(u);
        // How far its impulse is from the one its rate asks for, by its own bounds.
        let off = |r: usize| {
            let wide = det::max(limits[r][1].abs(), limits[r][0].abs());
            let scale = if wide.is_finite() { wide } else { det::max(next[r].abs(), gave[r].abs()) };
            (next[r] - gave[r]).abs() > scale * if self.n == 2 { SETTLED } else { MOVED }
        };
        let changed = if was == self.piece && self.piece[0] == 0 && self.n == 1 { false } else { (0..self.n).any(off) };
        if changed || was != self.piece {
            self.line = line;
        }
        changed
    }

    /// Adds it to its one body's block `blk` (where that is being filled) and right side `x`.
    pub(crate) fn fold(&self, blk: Option<&mut [f64; 36]>, x: &mut [f64]) {
        let mut soft = [[0.0; 6]; 2];
        for (k, j) in soft.iter_mut().enumerate().take(self.line.n) {
            *j = self.mixed(k, 0);
            let push = self.line.rhs[k] / self.line.sigma[k];
            x.iter_mut().zip(j.iter()).for_each(|(x, j)| *x += j * push);
        }
        self.push_on(0, x);
        let Some(blk) = blk else { return };
        for (k, j) in soft.iter().enumerate().take(self.line.n) {
            let stiff = 1.0 / self.line.sigma[k];
            for (row, a) in blk.as_chunks_mut::<6>().0.iter_mut().zip(j) {
                row.iter_mut().zip(j).for_each(|(m, b)| *m += a * stiff * b);
            }
        }
    }

    /// Adds its constant push to the right side `x` of the body in its slot `slot`.
    pub(crate) fn push_on(&self, slot: usize, x: &mut [f64]) {
        for r in 0..self.n {
            let push = self.line.push[r];
            if push != 0.0 {
                x.iter_mut().zip(&self.base.jac[r][slot]).for_each(|(x, j)| *x += j * push);
            }
        }
    }

    /// Soft row `k` of its line on the body in its slot `slot`.
    fn mixed(&self, k: usize, slot: usize) -> [f64; 6] {
        let [a, b] = self.line.mix[k];
        let (p, q) = (&self.base.jac[0][slot], &self.base.jac[1][slot]);
        core::array::from_fn(|c| a * p[c] + b * q[c])
    }

    /// Fills its row group's rows from its line, those it has none for off.
    pub(crate) fn fill(&self, rows: &mut Rows) {
        for r in 0..rows.n {
            let on = r < self.line.n;
            for slot in 0..rows.nb {
                rows.jac[r][slot] = if on { self.mixed(r, slot) } else { [0.0; 6] };
            }
            let (sigma, rhs) = if on { (self.line.sigma[r], self.line.rhs[r]) } else { (OFF, 0.0) };
            rows.set(r, sigma, rhs);
        }
    }

    /// The effort it puts on model joint `joint`'s free motion through that joint, as the impulses `given` say.
    pub(crate) fn efforts<'a>(
        externals: &'a [External],
        given: &'a [Given],
    ) -> impl Iterator<Item = (usize, DVec3)> + 'a {
        externals.iter().zip(given).flat_map(|(e, g)| {
            e.sides.iter().flatten().filter_map(|s| match *s {
                Side::Joint { joint, effort } => Some((joint, effort * g.impulse)),
                Side::Body { .. } => None,
            })
        })
    }
}

/// The solver's joints by the model's.
#[derive(Clone, Copy)]
pub(crate) struct Joints<'a> {
    pub(crate) joints: &'a [Joint],
    pub(crate) of: &'a [Option<usize>],
}

impl<'a> Joints<'a> {
    /// Model joint `joint`, if it moves, and its place among the solver's.
    fn get(self, joint: usize) -> Option<(&'a Joint, usize)> {
        let at = self.of.get(joint).copied().flatten()?;
        self.joints.get(at).map(|j| (j, at))
    }
}
