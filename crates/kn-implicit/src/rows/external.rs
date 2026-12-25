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
//! **A pair on its ellipse.** Two rows that share a friction ellipse give the impulse on it that does the most work against
//! their slip: Coulomb's law where the ellipse is a circle (the associated return mapping: Simo and Hughes, *Computational
//! Inelasticity*, 1998, §1.4). A sliding pair is a constant push at the ellipse beside one soft row along it
//! ([`Unit::slide`]).
//!
//! **Where it goes.** A unit (a row, or a pair) that moves one body is folded into that body's diagonal block as a
//! contact is, which costs the factorisation nothing; one that joins more is a row group of its own.
#![expect(
    clippy::indexing_slicing,
    reason = "a unit's rows, mixes and slots are arrays of two and six, indexed by counts below them"
)]

use kn_math::{DVec3, det};

use super::stand::Stand;
use super::{BODIES, OFF, Rows, dot6};
use crate::body::{Body, Light, Member};
use crate::external::{External, Given, Law, Side};
use crate::model::Kind;
use crate::rows::joint::{Frames, Joint};

/// The push that bodies may keep, m/s: it lifts them 5 µm, and spares the solve that takes it out.
const CALM: f64 = 0.01;

/// Its velocities, by body.
type Velocities<'a> = &'a [(DVec3, DVec3)];

/// A unit's rows on the bodies they move: two rows at the most, where a whole [`Rows`] has room for six and three quarters of a unit was
/// that, unused, and cleared and carried about at every step.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Few {
    /// The bodies, static ones left out, and how many.
    pub(crate) bodies: [usize; BODIES],
    pub(crate) nb: usize,
    /// Each row on each body: linear then angular, world.
    pub(crate) jac: [[[f64; 6]; BODIES]; 2],
}

impl Few {
    /// Empty rows over `list`.
    pub(crate) fn new(list: &[usize]) -> Self {
        let mut bodies = [0; BODIES];
        bodies.iter_mut().zip(list).for_each(|(slot, &i)| *slot = i);
        Self { bodies, nb: list.len().min(BODIES), jac: [[[0.0; 6]; BODIES]; 2] }
    }

    /// Adds `lin, ang` to row `r` on body `i` (nothing for a body it does not move).
    fn add(&mut self, r: usize, i: usize, lin: DVec3, ang: DVec3) {
        let Some(slot) = self.bodies.iter().take(self.nb).position(|&b| b == i) else { return };
        let more = [lin.x, lin.y, lin.z, ang.x, ang.y, ang.z];
        self.jac[r][slot].iter_mut().zip(more).for_each(|(j, more)| *j += more);
    }
}

/// A unit, a row or a pair, as the system takes it.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Unit {
    pub(crate) on: Stand,
    /// Its rows on the bodies they move, at this step's start.
    pub(crate) base: Few,
    /// Its row group, where it joins more than one body.
    pub(crate) group: Option<usize>,
}

/// Each external row's law, by its place.
fn laws(rows: &[External]) -> impl Fn(usize) -> Law {
    |i| rows.get(i).map_or_else(Law::default, |e| e.law)
}

impl Unit {
    /// The units of `rows`: each pair once, every other row alone.
    pub(crate) fn all(rows: &[External]) -> Vec<Self> {
        // Room for all at once: each is some hundreds of bytes, and a growing list would carry them along.
        let mut all = Vec::with_capacity(rows.len());
        all.extend(Stand::all(rows.len(), |i| rows.get(i)?.partner).map(|on| Self {
            on,
            base: Few::new(&[]),
            group: None,
        }));
        all
    }

    /// How many rows it has.
    pub(crate) const fn count(&self) -> usize {
        self.on.n
    }

    /// The bodies its sides name, moving or not.
    pub(crate) fn named(&self, externals: &[External], members: &[Member], joints: Joints<'_>) -> Vec<usize> {
        let mut out = Vec::new();
        for e in self.on.rows.iter().take(self.on.n).filter_map(|&i| externals.get(i)) {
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
        (bodies, members, light): (&[Body], &[Member], &[Light]),
        (joints, frames): (Joints<'_>, &[Frames]),
    ) {
        for row in self.base.jac.iter_mut().take(self.on.n) {
            row.iter_mut().take(self.base.nb).for_each(|j| *j = [0.0; 6]);
        }
        for r in 0..self.on.n {
            let Some(e) = externals.get(self.on.rows[r]) else { continue };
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
        }
        let moves = [0, 1].map(|r| if r < self.on.n { self.moves(r, light) } else { [0.0; 2] });
        let slips = self.rates(|i| bodies.get(i).map(|b| (b.v, b.w)));
        self.on.start(&laws(externals), given, (moves, slips));
    }

    /// How far a unit impulse along row `r` moves it, were its bodies free, and were each as heavy as all its joints join it to
    /// ([`Light::share`]): a gram on a slide of a table of 50 t gives as the table does.
    fn moves(&self, r: usize, light: &[Light]) -> [f64; 2] {
        let slots = self.base.jac[r].iter().zip(&self.base.bodies).take(self.base.nb);
        let each = slots.filter_map(|(j, &i)| {
            let b = light.get(i)?;
            let (lin, ang) = (DVec3::new(j[0], j[1], j[2]), DVec3::new(j[3], j[4], j[5]));
            let free = lin.length_squared() / b.mass + ang.dot(b.inverse.mul_vec(ang));
            Some([free, free * b.share])
        });
        each.fold([0.0; 2], |[a, b], [x, y]| [a + x, b + y])
    }

    /// Its rows' rates at the velocities `vel`.
    fn rates(&self, vel: impl Fn(usize) -> Option<(DVec3, DVec3)>) -> [f64; 2] {
        [0, 1].map(|r| {
            if r >= self.on.n {
                return 0.0;
            }
            let slots = self.base.jac[r].iter().zip(&self.base.bodies).take(self.base.nb);
            slots.filter_map(|(j, &i)| vel(i).map(|(v, w)| dot6(j, v, w))).sum()
        })
    }

    /// The two terms of the passes' search ([`Stand::along`]), `share` of the way to the velocities `vel`.
    pub(crate) fn along(&self, vel: Velocities<'_>, share: f64) -> [f64; 2] {
        self.on.along(self.rates(|i| vel.get(i).copied()), share)
    }

    /// Goes `share` of the way to the velocities `vel` that the last pass found ([`Stand::check`]). Whether the passes must go on
    /// for it.
    pub(crate) fn check(
        &mut self,
        externals: &[External],
        given: &mut [Given],
        (vel, share, fixed): (Velocities<'_>, f64, bool),
    ) -> bool {
        let u = self.rates(|i| vel.get(i).copied());
        self.on.check(&laws(externals), given, (u, share, fixed))
    }

    /// Finds its bounds afresh where they were fixed; whether they moved, and its line with them.
    pub(crate) fn rebound(&mut self, externals: &[External], given: &[Given]) -> bool {
        self.on.rebound(&laws(externals), given)
    }

    /// Its impulses and rates at the velocities `vel` its bodies keep.
    pub(crate) fn settle(&self, given: &mut [Given], vel: Velocities<'_>) {
        self.on.settle(given, self.rates(|i| vel.get(i).copied()));
    }

    /// The give of soft row `r` of the line it was solved with.
    pub(crate) const fn give(&self, r: usize) -> f64 {
        self.on.give(r)
    }

    /// Takes what its bodies are not to keep of its push out of the line it was solved with, `free` their velocities were
    /// nothing to hold them: a body on its way out by itself keeps that. Hands each soft row's change of rate to `put`, by row and by
    /// its slots' jacobians, as a change of the row's right side; whether there was any.
    pub(crate) fn let_go(&mut self, free: Velocities<'_>, mut put: impl FnMut(&Self, usize, f64)) -> bool {
        if self.on.solved.n != self.on.n || self.on.piece != 0 || self.on.push.iter().all(|p| p.abs() <= CALM) {
            return false;
        }
        let u = self.rates(|i| free.get(i).copied());
        for r in 0..self.on.n {
            let kept = if self.on.n == 1 { det::clamp(u[0], CALM, det::max(self.on.push[0], CALM)) } else { 0.0 };
            let drop = self.on.push[r] - kept;
            if drop == 0.0 || self.on.n == 1 && self.on.push[0] <= CALM {
                continue;
            }
            self.on.solved.rhs[r] -= drop;
            put(self, r, -drop);
        }
        true
    }

    /// Takes a push that got nowhere out of the line it was solved with, but for as fast as it got (`now` are the velocities its bodies
    /// came to); as [`Unit::let_go`]. A part held from both sides is not drawn out of either: its impulse, carried on, grew every step (a
    /// wedged tower of 60 kg pressed with 80 kN after ten), and moved all the same, it wound up the joint that held it (a turntable of
    /// 25 t came back off a stop with two thirds more energy).
    pub(crate) fn give_up(&mut self, now: Velocities<'_>, mut put: impl FnMut(&Self, usize, f64)) -> bool {
        if self.on.n != 1 || self.on.solved.n != 1 || self.on.piece != 0 || self.on.push[0] <= 0.0 {
            return false;
        }
        let u = self.rates(|i| now.get(i).copied());
        if u[0] >= 0.5 * self.on.push[0] {
            return false;
        }
        let drop = self.on.push[0] - det::max(u[0], 0.0);
        self.on.push[0] -= drop;
        self.on.solved.rhs[0] -= drop;
        put(self, 0, -drop);
        true
    }

    /// Adds it to its one body's block `blk` (where that is being filled) and right side `x`.
    pub(crate) fn fold(&self, blk: Option<&mut [f64; 36]>, x: &mut [f64]) {
        let mut soft = [[0.0; 6]; 2];
        for (k, j) in soft.iter_mut().enumerate().take(self.on.line.n) {
            *j = self.mixed(k, 0);
            let push = self.on.line.rhs[k] / self.on.line.sigma[k];
            x.iter_mut().zip(j.iter()).for_each(|(x, j)| *x += j * push);
        }
        self.push_on(0, x);
        let Some(blk) = blk else { return };
        for (k, j) in soft.iter().enumerate().take(self.on.line.n) {
            let stiff = 1.0 / self.on.line.sigma[k];
            for (row, a) in blk.as_chunks_mut::<6>().0.iter_mut().zip(j) {
                row.iter_mut().zip(j).for_each(|(m, b)| *m += a * stiff * b);
            }
        }
    }

    /// Adds its constant push to the right side `x` of the body in its slot `slot`.
    pub(crate) fn push_on(&self, slot: usize, x: &mut [f64]) {
        for r in 0..self.on.n {
            let push = self.on.line.push[r];
            if push != 0.0 {
                x.iter_mut().zip(&self.base.jac[r][slot]).for_each(|(x, j)| *x += j * push);
            }
        }
    }

    /// Soft row `k` of its line on the body in its slot `slot`.
    fn mixed(&self, k: usize, slot: usize) -> [f64; 6] {
        let [a, b] = self.on.line.mix[k];
        let (p, q) = (&self.base.jac[0][slot], &self.base.jac[1][slot]);
        core::array::from_fn(|c| a * p[c] + b * q[c])
    }

    /// Fills its row group's rows from its line, those it has none for off.
    pub(crate) fn fill(&self, rows: &mut Rows) {
        for r in 0..rows.n {
            let on = r < self.on.line.n;
            for slot in 0..rows.nb {
                rows.jac[r][slot] = if on { self.mixed(r, slot) } else { [0.0; 6] };
            }
            let (sigma, rhs) = if on { (self.on.line.sigma[r], self.on.line.rhs[r]) } else { (OFF, 0.0) };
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
