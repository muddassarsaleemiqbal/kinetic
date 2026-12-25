//! What an external row asks on its law ([`Law`]), whatever it lies on: which piece it stands on, the line of that piece, and
//! whether the rates a pass found put it on another (`external.rs` says how the passes go).
#![expect(
    clippy::indexing_slicing,
    reason = "a stand's rows and mixes are arrays of two, indexed by counts below them"
)]

use kn_math::det;

use super::late;
use crate::external::{Given, Law};

/// A rigid row's give, as a share of what its impulse moves its bodies by were they free: it creeps by a millionth of
/// what it holds back, and its block stays well within what the factorisation's rounding takes.
const RIGID: f64 = 1e-6;
/// The same for a row that only pushes, and for friction: the softer, the sooner the passes settle which of a face's corners
/// stick and which slip.
const PRESSED: f64 = 1e-4;
/// The least give there is, as a share of what the row's impulse moves its bodies by were they free: what the rounding of
/// their blocks bears.
const LEAST: f64 = 1e-10;
/// How near a pair's impulse must be to its ellipse's, as a share of the ellipse, for its line to stand.
const SETTLED: f64 = 1e-5;
/// How far a bound may move, as a share of itself, before the passes go again for it.
const MOVED: f64 = 1e-4;

/// A unit's line this pass: soft rows, each a mix of its rows, and a constant push along each of its own.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Line {
    /// How many soft rows.
    pub(crate) n: usize,
    pub(crate) mix: [[f64; 2]; 2],
    pub(crate) sigma: [f64; 2],
    pub(crate) rhs: [f64; 2],
    /// The impulse each of its rows gives whatever its rate.
    pub(crate) push: [f64; 2],
}

impl Line {
    /// The impulses it gives at the rates `u`.
    pub(crate) fn at(&self, u: [f64; 2]) -> [f64; 2] {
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

/// A row, or two sharing a friction ellipse, on its law: what it asks and which piece of it it stands on, whatever it lies on.
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct Stand {
    /// Its rows among the externals.
    pub(crate) rows: [usize; 2],
    pub(crate) n: usize,
    /// Its give, each row's `γ`, no less than a rigid row's.
    soft: [f64; 2],
    /// The rate each row aims at.
    target: [f64; 2],
    /// The rates its line was laid at, and the bounds it was laid between: a pair's its ellipse's semi-axes.
    at: [f64; 2],
    limits: [[f64; 2]; 2],
    /// Which piece it stands on: a row's lower bound, `−1`, its upper, `1`, or neither; `1` for a pair that slides.
    pub(crate) piece: i8,
    pub(crate) line: Line,
    /// The line the last pass was solved with.
    pub(crate) solved: Line,
    /// The rate each row aims at that its bodies do not keep ([`Law::push`]).
    pub(crate) push: [f64; 2],
}

/// A row's bounds at the rate `u`.
fn bounds(law: &Law, u: f64, given: &[Given]) -> [f64; 2] {
    if let Some(g) = law.grip {
        let push = given.get(g.normal).map_or(0.0, |n| det::max(n.impulse, 0.0));
        let most = g.hold + g.mu * push;
        return [-most, most];
    }
    let wide = law.slope * u.abs();
    if wide == 0.0 {
        return [law.least, law.most];
    }
    // A friction that falls with its slip falls to nothing, not past it.
    [det::min(law.least - wide, 0.0), det::max(law.most + wide, 0.0)]
}

impl Stand {
    /// Each of `rows` rows alone, or with the one that shares its ellipse and names it back: which they are, and how many.
    pub(crate) fn pairs(
        rows: usize,
        partner: impl Fn(usize) -> Option<usize>,
    ) -> impl Iterator<Item = ([usize; 2], usize)> {
        let paired = move |i: usize| {
            let p = partner(i)?;
            (p != i && partner(p) == Some(i)).then_some(p)
        };
        (0..rows).filter_map(move |i| match paired(i) {
            Some(p) if p < i => None,
            Some(p) => Some(([i, p], 2)),
            None => Some(([i, i], 1)),
        })
    }

    /// One for each of [`Stand::pairs`].
    pub(crate) fn all(rows: usize, partner: impl Fn(usize) -> Option<usize>) -> impl Iterator<Item = Self> {
        Self::pairs(rows, partner).map(|(rows, n)| Self { rows, n, ..Self::default() })
    }

    /// Takes the place of one that has stood before, for `n` of `rows`; [`Stand::start`] sets the rest.
    pub(crate) fn renew(&mut self, (rows, n): ([usize; 2], usize)) {
        (self.rows, self.n) = (rows, n);
        (self.soft, self.target, self.push) = ([0.0; 2], [0.0; 2], [0.0; 2]);
    }

    /// The line it starts the step on: a unit impulse along each of its rows moves it by `moves`, were its bodies free, and were each
    /// as heavy as all it is joined to; it slips by `slips` as the step begins.
    pub(crate) fn start(
        &mut self,
        laws: &impl Fn(usize) -> Law,
        given: &[Given],
        (moves, slips): ([[f64; 2]; 2], [f64; 2]),
    ) {
        for (r, [free, joined]) in moves.into_iter().enumerate().take(self.n) {
            let law = laws(self.rows[r]);
            let rigid = if law.grip.is_some() || law.least == 0.0 { PRESSED } else { RIGID };
            let (rigid, least) = (rigid * joined, LEAST * free);
            // Its damper by a mean of the step's rates ([`late`]), the first of them put on the side of what is aimed at.
            let (mut soft, mut target) = (law.soft, law.target);
            if law.drag > 0.0 && soft > 0.0 {
                let early = law.drag * (1.0 - late(law.drag * joined));
                let left = 1.0 / soft - early;
                (soft, target) = (1.0 / left, (target / soft - early * slips[r]) / left);
            }
            self.soft[r] = det::max(soft, det::max(rigid, least));
            // What a rigid row gives for the impulse it gave last is aimed off beforehand, so that one under a steady load
            // does not creep (the augmented Lagrangian's step: Hestenes, "Multiplier and gradient methods", *J. Optim. Theory
            // Appl.* 4(5), 1969).
            // Not where the row gives only for its bodies' lightness, far more than what they carry asks for: its impulse is then a drag that
            // stops the load in time, and aimed off it is a spring (a gram between a turntable of 25 t and a stop sent it back three times
            // as fast).
            let share = if least > rigid { rigid / least } else { 1.0 };
            let was = given.get(self.rows[r]).map_or(0.0, |g| g.impulse) * share;
            self.push[r] = law.push;
            self.target[r] = target + law.push + (self.soft[r] - soft) * was;
        }
        // From where the last step left it: at the rate it slips at, or at the one that asks for what it gave.
        self.at = [0, 1].map(|r| {
            let was = given.get(self.rows[r]).copied().unwrap_or_default();
            if was.bound { slips[r] } else { self.target[r] - self.soft[r] * was.impulse }
        });
        self.lay(laws, given);
    }

    /// Lays its line at the rates it stands at, between the bounds they and the impulses `given` make.
    fn lay(&mut self, laws: &impl Fn(usize) -> Law, given: &[Given]) {
        self.limits = self.bounds(laws, self.at, given);
        (self.line, self.piece) = self.line_at(self.at);
    }

    /// Its bounds at the rates `u`: a pair's its ellipse's semi-axes.
    fn bounds(&self, laws: &impl Fn(usize) -> Law, u: [f64; 2], given: &[Given]) -> [[f64; 2]; 2] {
        let first = bounds(&laws(self.rows[0]), u[0], given);
        [first, if self.n == 2 { bounds(&laws(self.rows[1]), u[1], given) } else { [0.0; 2] }]
    }

    /// Its law's line at the rates `u`, and the piece it is of.
    fn line_at(&self, u: [f64; 2]) -> (Line, i8) {
        let mut line = Line::default();
        if self.n == 2 {
            let axes = self.limits.map(|[_, a]| a);
            if axes.iter().any(|&a| a <= 0.0) {
                // A pair one of whose axes is nothing gives nothing.
                return (line, 1);
            }
            let share = [0, 1].map(|r| (self.target[r] - u[r]) / (self.soft[r] * axes[r]));
            if det::hypot(share[0], share[1]) <= 1.0 {
                line.n = 2;
                line.mix = [[1.0, 0.0], [0.0, 1.0]];
                line.sigma = self.soft;
                line.rhs = self.target;
                return (line, 0);
            }
            return (self.along_ellipse(axes, u), 1);
        }
        let [lo, hi] = self.limits[0];
        let ask = (self.target[0] - u[0]) / self.soft[0];
        if lo < hi && ask >= lo && ask <= hi {
            line.n = 1;
            line.mix[0] = [1.0, 0.0];
            line.sigma[0] = self.soft[0];
            line.rhs[0] = self.target[0];
            return (line, 0);
        }
        (line.push[0], _) = if ask < lo || lo >= hi { (lo, 0) } else { (hi, 0) };
        (line, if ask < lo || lo >= hi { -1 } else { 1 })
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

    /// What the step from the rates its line was laid at to `u` changes its impulses' work by along itself, by its line and,
    /// `share` of the way there, by its law: the two terms of [`search`].
    pub(crate) fn along(&self, u: [f64; 2], share: f64) -> [f64; 2] {
        let d = [0, 1].map(|r| u[r] - self.at[r]);
        let work = |a: [f64; 2], b: [f64; 2]| (0..self.n).map(|r| (a[r] - b[r]) * d[r]).sum::<f64>();
        let from = self.line.at(self.at);
        let part = [0, 1].map(|r| self.at[r] + share * d[r]);
        [work(self.line.at(u), from), work(self.line_at(part).0.at(part), from)]
    }

    /// Goes `share` of the way from the rates its line was laid at to `u`, which the last pass found, and lays its line there, between the bounds
    /// it had if they are `fixed`. Whether the passes must go on for it.
    pub(crate) fn check(
        &mut self,
        laws: &impl Fn(usize) -> Law,
        given: &mut [Given],
        (u, share, fixed): ([f64; 2], f64, bool),
    ) -> bool {
        let gave = self.line.at(u);
        self.solved = self.line;
        let was = self.piece;
        self.at.iter_mut().zip(u).take(self.n).for_each(|(at, u)| *at += share * (u - *at));
        if self.is_straight() {
            // Its one line is the whole of its law, wherever it stands.
            let impulse = if share < 1.0 { self.line.at(self.at)[0] } else { gave[0] };
            if let Some(g) = given.get_mut(self.rows[0]) {
                *g = Given { impulse, rate: u[0], bound: false };
            }
            return share < 1.0;
        }
        if !fixed {
            self.limits = self.bounds(laws, self.at, given);
        }
        let (line, piece) = self.line_at(self.at);
        let next = line.at(self.at);
        self.piece = piece;
        // A row's rest is between what the pass gave it and what its law gives there.
        for ((&row, impulse), rate) in self.rows.iter().zip(next).zip(u).take(self.n) {
            if let Some(g) = given.get_mut(row) {
                *g = Given { impulse, rate, bound: piece != 0 };
            }
        }
        // How far its impulse is from the one its rate asks for, by its own bounds.
        let limits = self.limits;
        let off = |r: usize| {
            let wide = det::max(limits[r][1].abs(), limits[r][0].abs());
            let scale = if wide.is_finite() { wide } else { det::max(next[r].abs(), gave[r].abs()) };
            (next[r] - gave[r]).abs() > scale * if self.n == 2 { SETTLED } else { MOVED }
        };
        let changed = share < 1.0 || !(was == 0 && piece == 0 && self.n == 1) && (0..self.n).any(off);
        if changed || was != piece {
            self.line = line;
        } else {
            for (&row, impulse) in self.rows.iter().zip(gave).take(self.n) {
                if let Some(g) = given.get_mut(row) {
                    g.impulse = impulse;
                }
            }
        }
        changed
    }

    /// Whether it is one row without bounds on its line: a spring, a damper, a rigid tie.
    fn is_straight(&self) -> bool {
        self.n == 1 && self.piece == 0 && self.limits[0] == [f64::NEG_INFINITY, f64::INFINITY]
    }

    /// Finds its bounds afresh where they were fixed; whether they moved, and its line with them.
    pub(crate) fn rebound(&mut self, laws: &impl Fn(usize) -> Law, given: &[Given]) -> bool {
        /// How far they may be off, as a share of themselves.
        const NEAR: f64 = 0.01;
        let limits = self.bounds(laws, self.at, given);
        let pairs = || limits.iter().zip(&self.limits).take(self.n).flat_map(|(to, was)| to.iter().zip(was));
        let most = pairs().map(|(to, was)| det::max(to.abs(), was.abs())).filter(|m| m.is_finite()).fold(0.0, det::max);
        if !pairs().any(|(to, was)| to != was && (to - was).abs() > NEAR * most) {
            return false;
        }
        self.limits = limits;
        (self.line, self.piece) = self.line_at(self.at);
        true
    }

    /// Its impulses at the rates `u`, which its bodies keep, and those.
    pub(crate) fn settle(&self, given: &mut [Given], u: [f64; 2]) {
        let gave = self.solved.at(u);
        for r in 0..self.n {
            if let Some(g) = given.get_mut(self.rows[r]) {
                (g.impulse, g.rate) = (gave[r], u[r]);
            }
        }
    }

    /// The give of soft row `r` of the line it was solved with.
    pub(crate) const fn give(&self, r: usize) -> f64 {
        self.solved.sigma[r]
    }
}
