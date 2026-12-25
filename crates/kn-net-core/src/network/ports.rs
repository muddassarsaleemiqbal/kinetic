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

use super::shares::Shares;
use super::{Network, PortLine, PortRhs};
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
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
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

/// A port's state between its nudge and its line, and the buffers one thread reuses across the ports it linearises.
#[derive(Default)]
struct Scratch<S: Scalar> {
    /// Its terminals as its component's local nodes (where it has no component), and their potentials.
    terms: Vec<usize>,
    v: Vec<S>,
    /// The potentials it pushes with over the step.
    push: Vec<S>,
    /// Its terminal flows at its rate and nudged, and their Jacobian (unused).
    f0: Vec<S>,
    f1: Vec<S>,
    jac: Vec<S>,
    /// The nudge's solve at its terminals, and the solve's buffers.
    at: Vec<(usize, S)>,
    y: Vec<S>,
    rows: Vec<usize>,
    /// Its terminals' potentials moved along the nudge.
    moved: Vec<S>,
}

/// What a port's linearisation reads from the network around it.
struct Around<'a, S: Scalar> {
    ctx: Ctx,
    owner: &'a [usize],
    components: &'a [super::component::Component<S>],
    last_points: &'a [Point],
    secant: bool,
    shares: &'a Shares<S>,
}

/// Element `index`'s line (and its kept point, under the secant line), found with its own component's factorisation:
/// its effort, its terminal flows nudged in its rate as the right-hand side of a solve along its terminals' paths in
/// the elimination tree alone (`Lu::solve_at`), and the effort at the potentials that solve moves them to. `None` for
/// an element with no port. Reads nothing but its own element and its own component, so ports are linearised side by
/// side, each the same on any thread.
fn line_of<S: Scalar>(
    index: usize,
    e: &mut dyn Element<S>,
    around: &Around<'_, S>,
    w: &mut Scratch<S>,
) -> Option<(PortLine<S>, Option<Point>)> {
    e.port()?;
    let ctx = &around.ctx;
    let component = around.owner.get(index).copied().unwrap_or(usize::MAX);
    let part = around.components.get(component);
    let n = e.terminals().len();
    let terms: &[usize] = match part {
        Some(c) => c.elements.binary_search(&index).ok().and_then(|k| c.terms.get(k)).map_or(&[], Vec::as_slice),
        None => {
            w.terms.clear();
            w.terms.resize(n, 0);
            &w.terms
        }
    };
    w.v.clear();
    w.v.extend(terms.iter().map(|&k| part.and_then(|c| c.x.get(k)).copied().unwrap_or(S::ZERO)));
    let (rate, position) = e.motion();
    // What it pushes with over the step, where its nodes store what it moves (`network/shares.rs`).
    w.push.clear();
    w.push.extend(terms.iter().zip(&w.v).map(|(&t, &end)| {
        let node = t.checked_sub(1).and_then(|k| part?.nodes.get(k));
        node.and_then(|&n| around.shares.push(n)).unwrap_or(end)
    }));
    let effort = e.effort(ctx, &w.push);
    let delta = 1e-3 * kn_math::det::max(rate.abs(), 1.0);
    for buf in [&mut w.f0, &mut w.f1] {
        buf.clear();
        buf.resize(n, S::ZERO);
    }
    w.jac.clear();
    w.jac.resize(n * n, S::ZERO);
    e.eval(ctx, &w.v, &mut w.f0, &mut w.jac);
    e.set_motion(rate + delta, position);
    w.jac.iter_mut().for_each(|j| *j = S::ZERO);
    e.eval(ctx, &w.v, &mut w.f1, &mut w.jac);
    e.set_motion(rate, position);
    let mut rhs = PortRhs::from_iter(
        terms.iter().zip(w.f0.iter().zip(&w.f1)).filter(|(t, _)| **t != 0).map(|(&t, (&a, &b))| (t - 1, a - b)),
    );
    w.at.clear();
    w.at.extend_from_slice(rhs.as_slice());
    if let Some(c) = part {
        c.lu.solve_at(&mut w.at, &mut w.y, &mut w.rows);
    }
    let mut at = w.at.iter();
    w.moved.clear();
    w.moved.extend(
        terms.iter().zip(&w.push).map(|(&t, &vi)| if t == 0 { vi } else { vi + at.next().map_or(S::ZERO, |a| a.1) }),
    );
    e.set_motion(rate + delta, position);
    let pushed = e.effort(ctx, &w.moved);
    e.set_motion(rate, position);
    rhs.scale(S::real(1.0 / delta));
    let own = -(pushed - effort) / delta;
    let (damping, point) = if around.secant {
        // The last points are in the elements' order, as the lines are.
        let last =
            around.last_points.binary_search_by_key(&index, |p| p.element).ok().and_then(|k| around.last_points.get(k));
        (secant(last, rate, effort, own), Some(keep_point(last, index, (rate, effort, own))))
    } else {
        (own, None)
    };
    Some((PortLine { element: index, component, rate, effort, damping, rhs }, point))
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
            if !*m {
                *m = true;
                self.moved_count += 1;
            }
        } else {
            self.moved.resize(handle.index, false);
            self.moved.push(true);
            self.moved_count += 1;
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
        let k = self.lines.binary_search_by_key(&handle.index, |l| l.element).ok()?;
        let line = self.lines.get(k)?;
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

    /// The work the joints have put into the network through its ports since this was last asked, J: what they did not get back is heat in it, or
    /// in the pressure of what it holds.
    pub fn take_worked(&mut self) -> f64 {
        core::mem::take(&mut self.worked)
    }

    /// At a commit: the step's work through the ports, at the motions they have over it.
    pub(super) fn work_ports(&mut self) {
        let power = |l: &PortLine<S>| {
            let rate = self.elements.get(l.element).map_or(0.0, |e| e.motion().0);
            -(l.effort + l.damping * (l.rate - rate)) * rate
        };
        self.worked += self.ctx.dt.value() * self.lines.iter().map(power).sum::<f64>();
    }

    /// Finds each port's effort and its linearisation, with its own component's factorisation, the ports side by
    /// side ([`line_of`]); the lines are kept in the elements' order.
    pub(super) fn linearise_ports(&mut self) {
        self.lines.clear();
        let served = self.reuse_lines();
        let reused_count = self.lines.len();
        let count = self.moved_count.saturating_sub(reused_count);
        if count == 0 {
            if self.settings.secant {
                self.last_points.clear();
            }
            return;
        }
        let around = Around {
            ctx: self.ctx,
            owner: &self.owner,
            components: &self.components,
            last_points: &self.last_points,
            secant: self.settings.secant,
            shares: &self.shares,
        };
        let (moved, served) = (&self.moved, &served);
        // Those of the elements from `first` on, a chunk's in a list of its own: a filter over all of a harness's elements
        // side by side passed the scratch on from each to the next, 57,000 copies a step for 640 ports.
        let of = |first: usize, elements: &mut [Box<dyn Element<S>>]| {
            let mut w = Scratch::default();
            let ports = elements
                .iter_mut()
                .zip(first..)
                .filter(|(_, g)| moved.get(*g).copied().unwrap_or(false) && !served.get(*g).copied().unwrap_or(false));
            ports.filter_map(|(e, g)| line_of(g, e.as_mut(), &around, &mut w)).collect::<Vec<_>>()
        };
        let found: Vec<Vec<(PortLine<S>, Option<Point>)>> = if !self.settings.parallel || count <= NUDGES_PER_TASK {
            vec![of(0, &mut self.elements)]
        } else {
            // Elements a task: about `NUDGES_PER_TASK` moved ports' worth, wherever they lie among the elements.
            let per_task = (self.elements.len() * NUDGES_PER_TASK / count).max(NUDGES_PER_TASK);
            let chunks = self.elements.par_chunks_mut(per_task).enumerate();
            chunks.map(|(k, elements)| of(k * per_task, elements)).collect()
        };
        let mut points = Vec::with_capacity(if self.settings.secant { count } else { 0 });
        let reused = reused_count > 0;
        self.lines.reserve(count);
        for (line, point) in found.into_iter().flatten() {
            self.lines.push(line);
            points.extend(point);
        }
        if reused {
            self.lines.sort_by_key(|l| l.element);
        }
        if self.settings.secant {
            self.last_points = points;
        }
    }

    /// Moves the potentials along each port's line to its rate now set: each component's lines summed into one
    /// right-hand side (the lines are linear in the rates), so a component takes one solve however many ports it
    /// has.
    pub(super) fn correct_for_motion(&mut self) {
        if self.lines.is_empty() {
            return;
        }
        let mut dirty_count: usize = 0;
        for line in &self.lines {
            let Some(e) = self.elements.get(line.element) else { continue };
            // A port whose mean rate is the rate it was solved at moves nothing: a generator turning steadily. A
            // component whose every port is such keeps its potentials, and the residual known there, with no
            // solve: a 5,000-bus grid's quarter spent a full solve and a full residual on a correction of zero.
            let moved = e.motion().0 - line.rate;
            if moved == 0.0 {
                continue;
            }
            let (Some(c), Some(b), Some(dirty)) = (
                self.components.get_mut(line.component),
                self.motion_rhs.get_mut(line.component),
                self.motion_dirty.get_mut(line.component),
            ) else {
                continue;
            };
            c.residual_here = None;
            c.unready();
            // Moved now, it is no longer where its skipped solve left it: its steady elements commit at the moved
            // potentials (the round 20 review, finding 2: a line's and a load's readouts kept the step before's).
            c.skipped = false;
            if !*dirty {
                *dirty = true;
                dirty_count += 1;
                b.fill(S::ZERO);
            }
            let shift = S::real(moved);
            for &(k, r) in line.rhs.as_slice() {
                if let Some(bk) = b.get_mut(k) {
                    *bk += r * shift;
                }
            }
        }
        // Nothing moved: no parallel pass (its fork and join cost about 20 µs on ten threads).
        if dirty_count == 0 {
            return;
        }
        let components = &self.components;
        // A component whose factorisation failed is not moved (its solve gives zero).
        if !self.settings.parallel || dirty_count == 1 {
            let mut y = Vec::new();
            for ((b, dirty), c) in self.motion_rhs.iter_mut().zip(&self.motion_dirty).zip(components) {
                if *dirty {
                    c.lu.solve_using(b, &mut y);
                }
            }
        } else {
            self.motion_rhs.par_iter_mut().zip(self.motion_dirty.par_iter()).zip(components.par_iter()).for_each_init(
                Vec::new,
                |y, ((b, dirty), c)| {
                    if *dirty {
                        c.lu.solve_using(b, y);
                    }
                },
            );
        }
        for ((c, b), dirty) in self.components.iter().zip(&self.motion_rhs).zip(&mut self.motion_dirty) {
            if !*dirty {
                continue;
            }
            *dirty = false;
            for (&n, &d) in c.nodes.iter().zip(b) {
                if let Some(xi) = self.x.get_mut(n) {
                    *xi += d;
                }
            }
        }
    }
}
