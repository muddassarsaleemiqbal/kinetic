//! A network: nodes, the elements between them, and the solve that ties them.

mod newton;
mod ports;

use kn_units::{RadiansPerSecond, Seconds};

use crate::Scalar;
use crate::element::{Ctx, Domain, Element, Handle, Node};
use kn_sparse::{Lu, SolveError};

/// How a network is solved.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    /// Newton iterations allowed per step.
    pub max_iterations: u32,
}

impl Default for Settings {
    /// 40 iterations.
    fn default() -> Self {
        Self { max_iterations: 40 }
    }
}

/// How a solve went.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Report {
    /// Newton iterations taken.
    pub iterations: u32,
    /// Whether every node's conservation law and every potential settled within tolerance.
    pub converged: bool,
    /// The largest conservation error left, as a multiple of its domain's tolerance (≤ 1 when converged).
    pub residual: f64,
    /// Whether the symbolic factorisation was redone (the topology changed).
    pub refactored: bool,
    /// Unknowns (nodes other than the reference).
    pub unknowns: usize,
    /// Matrix entries stored, fill-in included.
    pub stored: usize,
}

/// A port's linearisation, found by [`Network::solve`] and used by [`Network::commit`].
#[derive(Clone, Debug)]
pub(crate) struct PortLine<S: Scalar> {
    pub(crate) element: usize,
    /// The port's rate when the step was solved.
    pub(crate) rate: f64,
    /// Its effort at that rate.
    pub(crate) effort: f64,
    /// The fall in effort per unit of rate.
    pub(crate) damping: f64,
    /// The change in every unknown per unit of rate.
    pub(crate) dx: Vec<S>,
}

/// A network of one scalar kind: `f64` for DC, fluids and heat; [`kn_math::Complex`] for AC phasors.
pub struct Network<S: Scalar> {
    pub(crate) settings: Settings,
    /// Each node's domain; index 0 is the reference.
    pub(crate) domains: Vec<Domain>,
    pub(crate) elements: Vec<Box<dyn Element<S>>>,
    /// Each node's potential; `x[0]` is the reference's zero.
    pub(crate) x: Vec<S>,
    /// Each nonlinear element's terminal potentials where it was last linearised, for its step limit
    /// ([`Element::limit`]); empty for an element not yet linearised.
    pub(crate) linearised: Vec<Vec<S>>,
    /// Which elements' ports have been given a motion ([`Network::set_motion`]); only those are linearised.
    pub(crate) moved: Vec<bool>,
    pub(crate) lu: Option<Lu<S>>,
    /// Each element's matrix entries' slots in `lu` (row-major over its terminals, `usize::MAX` where a terminal is
    /// the reference), and each unknown's diagonal slot, found with the symbolic factorisation.
    pub(crate) slots: Vec<Vec<usize>>,
    pub(crate) diagonal: Vec<usize>,
    /// Each unknown node's shunt to the reference at the last stamp (`gmin` scaled to its diagonal).
    pub(crate) shunts: Vec<f64>,
    pub(crate) ctx: Ctx,
    pub(crate) lines: Vec<PortLine<S>>,
    pub(crate) report: Report,
    /// The conservation error at the last commit, before the elements' states moved on.
    pub(crate) imbalance: f64,
    /// The scaled residual at the present potentials, when the last Newton step left it known (its last stamp was at
    /// them) and nothing has moved them since.
    pub(crate) residual_here: Option<f64>,
}

impl<S: Scalar> Default for Network<S> {
    fn default() -> Self {
        Self::new(Settings::default())
    }
}

impl<S: Scalar> Network<S> {
    /// An empty network.
    #[must_use]
    pub fn new(settings: Settings) -> Self {
        Self {
            settings,
            domains: vec![Domain::Electric],
            elements: Vec::new(),
            x: vec![S::ZERO],
            linearised: Vec::new(),
            moved: Vec::new(),
            lu: None,
            slots: Vec::new(),
            diagonal: Vec::new(),
            shunts: Vec::new(),
            ctx: Ctx { dt: Seconds::new(1.0 / 60.0), omega: RadiansPerSecond::ZERO },
            lines: Vec::new(),
            report: Report::default(),
            imbalance: 0.0,
            residual_here: None,
        }
    }

    /// A new node.
    pub fn node(&mut self, domain: Domain) -> Node {
        self.domains.push(domain);
        self.x.push(S::ZERO);
        self.lu = None;
        self.residual_here = None;
        Node(self.domains.len() - 1)
    }

    /// Adds an element; its terminals must be nodes of this network.
    pub fn add<T: Element<S>>(&mut self, element: T) -> Handle<T> {
        self.elements.push(Box::new(element));
        self.lu = None;
        self.residual_here = None;
        Handle::new(self.elements.len() - 1)
    }

    /// An element, by its handle.
    #[must_use]
    pub fn get<T: Element<S>>(&self, handle: Handle<T>) -> Option<&T> {
        let e: &dyn core::any::Any = self.elements.get(handle.index)?.as_ref();
        e.downcast_ref::<T>()
    }

    /// An element to change (a switch thrown, a valve moved), by its handle. A change takes effect at the next
    /// solve; the topology (and so the symbolic factorisation) is unaffected.
    pub fn get_mut<T: Element<S>>(&mut self, handle: Handle<T>) -> Option<&mut T> {
        self.residual_here = None;
        let e: &mut dyn core::any::Any = self.elements.get_mut(handle.index)?.as_mut();
        e.downcast_mut::<T>()
    }

    /// A node's potential at the last commit, in its domain's SI unit.
    #[must_use]
    pub fn potential(&self, node: Node) -> S {
        self.x.get(node.0).copied().unwrap_or(S::ZERO)
    }

    /// Every node but the reference, in the order they were made.
    pub fn nodes(&self) -> impl Iterator<Item = Node> + '_ {
        (1..self.domains.len()).map(Node)
    }

    /// Nodes other than the reference.
    #[must_use]
    pub fn node_count(&self) -> usize {
        self.domains.len().saturating_sub(1)
    }

    /// Elements.
    #[must_use]
    pub fn element_count(&self) -> usize {
        self.elements.len()
    }

    /// A node's domain.
    #[must_use]
    pub fn domain(&self, node: Node) -> Option<Domain> {
        self.domains.get(node.0).copied()
    }

    /// Sets the AC network's electrical angular frequency (the generators' speed times their pole pairs).
    pub fn set_frequency(&mut self, omega: RadiansPerSecond) {
        self.ctx.omega = omega;
    }

    /// The electrical angular frequency.
    #[must_use]
    pub fn frequency(&self) -> RadiansPerSecond {
        self.ctx.omega
    }

    /// How the last solve went.
    #[must_use]
    pub fn report(&self) -> Report {
        self.report
    }

    /// Solves the step ahead of `dt` at the ports' present motion: the potentials are found by Newton's method,
    /// and each port's effort and its linearisation in the port's rate (see [`Network::drive`]).
    ///
    /// # Errors
    ///
    /// [`SolveError::Singular`] if the matrix could not be factorised.
    pub fn solve(&mut self, dt: Seconds) -> Result<Report, SolveError> {
        self.ctx.dt = dt;
        let report = self.newton()?;
        self.linearise_ports();
        self.report = report;
        Ok(report)
    }

    /// Finishes the step: the potentials are moved to each port's motion now set (the mean over the step, from
    /// the multibody solver) along the step's linearisation, Newton's method finishes them where the network is
    /// nonlinear, and every element's state advances. Couple at 1/240 s or finer: at 1/60 s a stiff hydraulic
    /// circuit's finished commit drifted from the line the multibody solver used and rang
    /// (`docs/decisions.md`, entry 4).
    pub fn commit(&mut self) {
        let moved = !self.lines.is_empty();
        self.correct_for_motion();
        let known = self.residual_here.take().filter(|_| !moved);
        self.imbalance = known.unwrap_or_else(|| self.scaled_residual(&self.x));
        if self.imbalance > 1.0 {
            // A nonlinear network moved off its line: Newton finishes from there, so every node's law holds at
            // the commit. The matrix was factorised a moment ago, so it cannot have become singular; a failure
            // leaves the corrected potentials in place and shows in the imbalance.
            if let Ok(r) = self.newton() {
                self.report.iterations += r.iterations;
                self.report.converged &= r.converged;
            }
            self.imbalance = self.scaled_residual(&self.x);
        }
        let ctx = self.ctx;
        let mut v = Vec::new();
        for e in &mut self.elements {
            v.clear();
            v.extend(e.terminals().iter().map(|n| self.x.get(n.0).copied().unwrap_or(S::ZERO)));
            e.commit(&ctx, &v);
        }
        self.lines.clear();
    }

    /// Solves and commits in one, for a network with no mechanical ports (or ports held still).
    ///
    /// # Errors
    ///
    /// As [`Network::solve`].
    pub fn step(&mut self, dt: Seconds) -> Result<Report, SolveError> {
        let r = self.solve(dt)?;
        self.commit();
        Ok(r)
    }

    /// The largest conservation error at any node at the last commit, from the elements' own flows at the
    /// committed potentials (and the shunts to the reference), as a multiple of the node's domain tolerance: at most 1 when
    /// converged.
    #[must_use]
    pub fn imbalance(&self) -> f64 {
        self.imbalance
    }

    /// The terminal potentials of an element.
    pub(crate) fn terminal_potentials(&self, e: &dyn Element<S>, v: &mut Vec<S>) {
        v.clear();
        v.extend(e.terminals().iter().map(|n| self.x.get(n.0).copied().unwrap_or(S::ZERO)));
    }
}
