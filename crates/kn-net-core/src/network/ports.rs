//! The no-magic link to the multibody solver: each mechanical port's effort, and how it falls with the port's rate.
//!
//! After the step's potentials converge, each port's rate is nudged and the change in its terminals' potentials is
//! found with the step's own factorisation (`Δx = −G⁻¹ Δf`, solved for those unknowns alone). The effort's change
//! gives the port's
//! damping `c = −∂effort/∂rate`: an electric motor's `k²/R`, a cylinder's `A²/(G + C/Δt)`. The multibody solver
//! applies `effort − c (rate − rate₀)` implicitly in each substep, so the stiffest coupling stays stable, and at the
//! step's end the potentials move along the same line to the port's actual mean rate before any state is committed:
//! both solvers see the same step (`docs/decisions.md`, entry 4). Only ports the multibody solver has moved
//! ([`Network::set_motion`]) are linearised; any other port is held still.

use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters, NewtonSecondsPerMeter, Newtons};

use rayon::prelude::*;

use super::{Network, PortLine};
use crate::Scalar;
use crate::element::{Ctx, Element, Handle, PortDrive, PortKind, PortMotion};

/// Ports whose lines one task solves at least: a line's solve walks its terminals' paths to the root of the
/// elimination tree, a third of a microsecond each (scene E's 46 in 16 µs), so a few dozen cost less than handing
/// them to other threads: split finer, scene E's network step took 0.54 ms rather than 0.49.
const NUDGES_PER_TASK: usize = 64;

/// The most the secant line's damping may be of the largest of the points' own (`secant`).
const SECANT_CAP: f64 = 2.0;

/// Points kept per port for the secant line (`secant`).
const SECANT_POINTS: usize = 3;

/// A moved port's last points at its solves (rate, effort, own damping), newest first, for
/// [`super::Settings::secant`].
#[derive(Clone, Copy, Debug)]
pub(crate) struct Point {
    element: usize,
    points: [(f64, f64, f64); SECANT_POINTS],
    kept: usize,
}

/// The damping a port's line takes under [`super::Settings::secant`]: its own `damping` at `(rate, effort)`, or the
/// steepest chord to one of its last points where that is steeper, up to [`SECANT_CAP`] times the largest own damping
/// among them.
///
/// A port whose effort has a kink between the rates of two steps is linearised on one side, moved past the kink by the
/// multibody solver on that line, linearised on the other side and moved back: in the implicit spike two of the crane's
/// cylinders sat on a chamber's cavitation, a line of 0.41 MN·s/m on one side and 5.2 MN·s/m on the other, and their
/// rods reversed at 0.8 mm/s every step, the chamber swinging between 260 kPa and a vacuum, with Newton's method taking
/// 7 iterations every other step. A chord through points on both sides of the kink is regula falsi's step (Dahlquist and
/// Björck, *Numerical Methods*, 1974, §6.2): the next rate lands between them, and the steps close in on the kink. Each
/// line still passes through its own point, so only the slope through it changes, and more damping is stable at any
/// size in the multibody solver's implicit step. One point was not enough: across a step that stayed on the soft side,
/// the chord to it was as soft, and the rods overshot again every fourth step.
fn secant(last: Option<&Point>, rate: f64, effort: f64, damping: f64) -> f64 {
    let Some(p) = last else { return damping };
    let mut cap = damping;
    let mut steepest = damping;
    for &(r, e, d) in p.points.iter().take(p.kept) {
        cap = cap.max(d);
        let turn = rate - r;
        if turn != 0.0 {
            let chord = -(effort - e) / turn;
            if chord.is_finite() {
                steepest = steepest.max(chord);
            }
        }
    }
    steepest.min(SECANT_CAP * cap).max(damping)
}

/// A port's points with `(rate, effort, damping)` added, newest first.
fn keep_point(last: Option<&Point>, element: usize, point: (f64, f64, f64)) -> Point {
    let mut points = [(0.0, 0.0, 0.0); SECANT_POINTS];
    let mut kept = 1;
    if let Some(first) = points.first_mut() {
        *first = point;
    }
    if let Some(p) = last {
        for (slot, &old) in points.iter_mut().skip(1).zip(p.points.iter().take(p.kept)) {
            *slot = old;
            kept += 1;
        }
    }
    Point { element, points, kept }
}

/// A port's state between its nudge and its line.
struct Nudged<S: Scalar> {
    element: usize,
    component: usize,
    /// Its terminals as its component's local nodes, and their potentials.
    terms: Vec<usize>,
    v: Vec<S>,
    rate: f64,
    position: f64,
    delta: f64,
    effort: f64,
    /// The right-hand side of its component's solve for the nudge (local unknown, value), and the solve's answer
    /// at those unknowns.
    rhs: Vec<(usize, S)>,
    at: Vec<(usize, S)>,
}

impl<S: Scalar> Network<S> {
    /// Sets a port's motion from the multibody solver: before [`Network::solve`] its present motion, before
    /// [`Network::commit`] its mean over the step. Ignored for an element with no port.
    pub fn set_motion<T: Element<S>>(&mut self, handle: Handle<T>, motion: PortMotion) {
        self.touch(handle.index);
        if let Some(c) = self.owner.get(handle.index).and_then(|&c| self.components.get_mut(c)) {
            c.residual_here = None;
            c.ports = true;
            c.hot = true;
        }
        let Some(e) = self.elements.get_mut(handle.index) else { return };
        if let Some(m) = self.moved.get_mut(handle.index) {
            *m = true;
        } else {
            self.moved.resize(handle.index, false);
            self.moved.push(true);
        }
        let (rate, position) = match motion {
            PortMotion::Turning { angle, rate } => (rate.value(), angle.value()),
            PortMotion::Sliding { travel, rate } => (rate.value(), travel.value()),
        };
        e.set_motion(rate, position);
    }

    /// The drive a port puts on its joint over the step just solved (see [`PortDrive`]).
    #[must_use]
    pub fn drive<T: Element<S>>(&self, handle: Handle<T>) -> Option<PortDrive> {
        let line = self.lines.iter().find(|l| l.element == handle.index)?;
        let at_zero = line.effort + line.damping * line.rate;
        Some(match self.elements.get(handle.index)?.port()? {
            PortKind::Rotary => PortDrive::Torque {
                torque: NewtonMeters::new(at_zero),
                damping: NewtonMeterSecondsPerRadian::new(line.damping),
            },
            PortKind::Linear => {
                PortDrive::Force { force: Newtons::new(at_zero), damping: NewtonSecondsPerMeter::new(line.damping) }
            }
        })
    }

    /// Finds each port's effort and its linearisation, with its own component's factorisation: each port's
    /// element is evaluated in turn (a nudge to its rate), and the solves for its terminals run side by side, each
    /// along its terminals' paths in the elimination tree alone (`Lu::solve_at`).
    pub(super) fn linearise_ports(&mut self) {
        self.lines.clear();
        let served = self.reuse_lines();
        let ctx = self.ctx;
        let mut nudged = Vec::new();
        for index in 0..self.elements.len() {
            if served.get(index).copied().unwrap_or(false) {
                continue;
            }
            // A port nothing has moved is held still and needs no line: a harness's 550 motors on no shaft cost
            // a solve each, every step (core stress gate, scene C).
            if !self.moved.get(index).copied().unwrap_or(false) {
                continue;
            }
            if let Some(n) = self.nudge(index, &ctx) {
                nudged.push(n);
            }
        }
        let components = &self.components;
        nudged.par_iter_mut().with_min_len(NUDGES_PER_TASK).for_each_init(
            || (Vec::new(), Vec::new()),
            |(y, rows), n| {
                n.at.clone_from(&n.rhs);
                if let Some(c) = components.get(n.component) {
                    c.lu.solve_at(&mut n.at, y, rows);
                }
            },
        );
        let mut points = Vec::new();
        for n in nudged {
            let Some(e) = self.elements.get_mut(n.element) else { continue };
            let mut at = n.at.iter();
            let moved: Vec<S> = n
                .terms
                .iter()
                .zip(&n.v)
                .map(|(&t, &vi)| if t == 0 { vi } else { vi + at.next().map_or(S::ZERO, |a| a.1) })
                .collect();
            e.set_motion(n.rate + n.delta, n.position);
            let pushed = e.effort(&ctx, &moved);
            e.set_motion(n.rate, n.position);
            let inv = S::real(1.0 / n.delta);
            let rhs = n.rhs.into_iter().map(|(k, r)| (k, r * inv)).collect();
            let own = -(pushed - n.effort) / n.delta;
            let (element, component, rate, effort) = (n.element, n.component, n.rate, n.effort);
            let damping = if self.settings.secant {
                // The last points are in the elements' order, as the nudges are.
                let last = self
                    .last_points
                    .binary_search_by_key(&element, |p| p.element)
                    .ok()
                    .and_then(|k| self.last_points.get(k));
                let damping = secant(last, rate, effort, own);
                points.push(keep_point(last, element, (rate, effort, own)));
                damping
            } else {
                own
            };
            self.lines.push(PortLine { element, component, rate, effort, damping, rhs });
        }
        if self.settings.secant {
            self.last_points = points;
        }
    }

    /// A port's effort, and the change in its terminal flows when its rate is nudged as the right-hand side of its
    /// component's solve; `None` for an element with no port.
    fn nudge(&mut self, index: usize, ctx: &Ctx) -> Option<Nudged<S>> {
        let e = self.elements.get_mut(index)?;
        e.port()?;
        let component = self.owner.get(index).copied().unwrap_or(usize::MAX);
        let part = self.components.get(component);
        let n = e.terminals().len();
        let terms: Vec<usize> = match part {
            Some(c) => c.elements.binary_search(&index).ok().and_then(|k| c.terms.get(k)).cloned().unwrap_or_default(),
            None => vec![0; n],
        };
        let v: Vec<S> = terms.iter().map(|&k| part.and_then(|c| c.x.get(k)).copied().unwrap_or(S::ZERO)).collect();
        let (rate, position) = e.motion();
        let effort = e.effort(ctx, &v);
        let delta = 1e-3 * kn_math::det::max(rate.abs(), 1.0);
        let (mut f0, mut f1, mut jac) = (vec![S::ZERO; n], vec![S::ZERO; n], vec![S::ZERO; n * n]);
        e.eval(ctx, &v, &mut f0, &mut jac);
        e.set_motion(rate + delta, position);
        jac.iter_mut().for_each(|j| *j = S::ZERO);
        e.eval(ctx, &v, &mut f1, &mut jac);
        e.set_motion(rate, position);
        let rhs = terms
            .iter()
            .zip(f0.iter().zip(&f1))
            .filter(|(t, _)| **t != 0)
            .map(|(&t, (&a, &b))| (t - 1, a - b))
            .collect();
        Some(Nudged { element: index, component, terms, v, rate, position, delta, effort, rhs, at: Vec::new() })
    }

    /// Moves the potentials along each port's line to its rate now set: each component's lines summed into one
    /// right-hand side (the lines are linear in the rates), so a component takes one solve however many ports it
    /// has.
    pub(super) fn correct_for_motion(&mut self) {
        let mut rhs: Vec<Option<Vec<S>>> = vec![None; self.components.len()];
        for line in &self.lines {
            let Some(e) = self.elements.get(line.element) else { continue };
            // A port whose mean rate is the rate it was solved at moves nothing: a generator turning steadily. A
            // component whose every port is such keeps its potentials, and the residual known there, with no
            // solve: a 5,000-bus grid's quarter spent a full solve and a full residual on a correction of zero.
            let moved = e.motion().0 - line.rate;
            if moved == 0.0 {
                continue;
            }
            let (Some(c), Some(b)) = (self.components.get_mut(line.component), rhs.get_mut(line.component)) else {
                continue;
            };
            c.residual_here = None;
            c.unready();
            // Moved now, it is no longer where its skipped solve left it: its steady elements commit at the moved
            // potentials (the round 20 review, finding 2: a line's and a load's readouts kept the step before's).
            c.skipped = false;
            let b = b.get_or_insert_with(|| vec![S::ZERO; c.nodes.len()]);
            let shift = S::real(moved);
            for &(k, r) in &line.rhs {
                if let Some(bk) = b.get_mut(k) {
                    *bk += r * shift;
                }
            }
        }
        // Nothing moved: no parallel pass (its fork and join cost about 20 µs on ten threads).
        if rhs.iter().all(Option::is_none) {
            return;
        }
        let components = &self.components;
        // A component whose factorisation failed is not moved (its solve gives zero).
        rhs.par_iter_mut().zip(components.par_iter()).for_each_init(Vec::new, |y, (b, c)| {
            if let Some(b) = b {
                c.lu.solve_using(b, y);
            }
        });
        for (c, b) in self.components.iter().zip(&rhs) {
            let Some(b) = b else { continue };
            for (&n, &d) in c.nodes.iter().zip(b) {
                if let Some(xi) = self.x.get_mut(n) {
                    *xi += d;
                }
            }
        }
    }
}
