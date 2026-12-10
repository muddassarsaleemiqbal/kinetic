//! The no-magic link to the multibody solver: each mechanical port's effort, and how it falls with the port's rate.
//!
//! After the step's potentials converge, each port's rate is nudged and the change in every potential is found by
//! one back-substitution with the step's own factorisation (`Δx = −G⁻¹ Δf`). The effort's change gives the port's
//! damping `c = −∂effort/∂rate`: an electric motor's `k²/R`, a cylinder's `A²/(G + C/Δt)`. The multibody solver
//! applies `effort − c (rate − rate₀)` implicitly in each substep, so the stiffest coupling stays stable, and at the
//! step's end the potentials move along the same line to the port's actual mean rate before any state is committed:
//! both solvers see the same step (`docs/decisions.md`, entry 4). Only ports the multibody solver has moved
//! ([`Network::set_motion`]) are linearised; any other port is held still.

use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters, NewtonSecondsPerMeter, Newtons};

use super::{Network, PortLine};
use crate::Scalar;
use crate::element::{Element, Handle, PortDrive, PortKind, PortMotion};

impl<S: Scalar> Network<S> {
    /// Sets a port's motion from the multibody solver: before [`Network::solve`] its present motion, before
    /// [`Network::commit`] its mean over the step. Ignored for an element with no port.
    pub fn set_motion<T: Element<S>>(&mut self, handle: Handle<T>, motion: PortMotion) {
        self.residual_here = None;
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

    /// Finds each port's effort and its linearisation.
    pub(super) fn linearise_ports(&mut self) {
        self.lines.clear();
        let Some(mut lu) = self.lu.take() else { return };
        let ctx = self.ctx;
        let (mut v, mut f0, mut f1, mut jac) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        for index in 0..self.elements.len() {
            let Some(e) = self.elements.get(index) else { continue };
            // A port nothing has moved is held still and needs no line: a harness's 550 motors on no shaft cost
            // a back-substitution and a 10,000-entry line each, every step (core stress gate, scene C).
            if e.port().is_none() || !self.moved.get(index).copied().unwrap_or(false) {
                continue;
            }
            let n = e.terminals().len();
            self.terminal_potentials(e.as_ref(), &mut v);
            let (rate, position) = e.motion();
            let effort = e.effort(&ctx, &v);
            let delta = 1e-3 * kn_math::det::max(rate.abs(), 1.0);
            f0.clear();
            f0.resize(n, S::ZERO);
            f1.clear();
            f1.resize(n, S::ZERO);
            jac.clear();
            jac.resize(n * n, S::ZERO);
            e.eval(&ctx, &v, &mut f0, &mut jac);
            let terminals: Vec<usize> = e.terminals().iter().map(|t| t.0).collect();
            let Some(e) = self.elements.get_mut(index) else { continue };
            e.set_motion(rate + delta, position);
            jac.iter_mut().for_each(|j| *j = S::ZERO);
            e.eval(&ctx, &v, &mut f1, &mut jac);
            let mut dx = vec![S::ZERO; lu.len()];
            for ((&t, &a), &b) in terminals.iter().zip(&f0).zip(&f1) {
                if let Some(d) = t.checked_sub(1).and_then(|k| dx.get_mut(k)) {
                    *d -= b - a;
                }
            }
            lu.solve(&mut dx);
            let moved: Vec<S> = terminals
                .iter()
                .zip(&v)
                .map(|(&t, &vi)| vi + t.checked_sub(1).and_then(|k| dx.get(k)).copied().unwrap_or(S::ZERO))
                .collect();
            let pushed = e.effort(&ctx, &moved);
            e.set_motion(rate, position);
            let inv = S::real(1.0 / delta);
            dx.iter_mut().for_each(|d| *d = *d * inv);
            let damping = -(pushed - effort) / delta;
            self.lines.push(PortLine { element: index, rate, effort, damping, dx });
        }
        self.lu = Some(lu);
    }

    /// Moves the potentials along each port's line to its rate now set.
    pub(super) fn correct_for_motion(&mut self) {
        for line in &self.lines {
            let Some(e) = self.elements.get(line.element) else { continue };
            let shift = S::real(e.motion().0 - line.rate);
            for (xi, &d) in self.x.iter_mut().skip(1).zip(&line.dx) {
                *xi += d * shift;
            }
        }
    }
}
