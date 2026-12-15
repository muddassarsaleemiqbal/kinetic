//! One connected part of a network (nodes joined by elements other than through the reference) and Newton's method
//! on its nodes' conservation laws, with a backtracking line search (Dennis & Schnabel, *Numerical Methods for
//! Unconstrained Optimization and Nonlinear Equations*, section 6.3) so a step from far away (a relief valve still
//! shut, a check valve at its knee) cannot overshoot.
//!
//! Parts that share no node but the reference have block-diagonal matrices, so each is solved on its own: a part
//! that has converged stops iterating while another (a switch just thrown, a fuse just blown) goes on, and the parts
//! are solved side by side, each the same whichever thread runs it.

mod accept;
mod fixed;
mod radial;

use super::Report;
use crate::Scalar;
use crate::element::{Ctx, Domain, Element, Limit};
use kn_sparse::{Lu, SolveError};

// Each node's shunt to the reference is its domain's `gmin` plus a fraction of its own diagonal
// (`Domain::shunt_per_diagonal`; issue #22).
// The factorisation does not pivot, so a part of the network joined to the reference only by its shunts (an
// unearthed generator and a delta primary, a closed loop of pipe behind shut valves) ends on a pivot equal to the
// sum of its shunts plus the elimination's rounding, of order ε times its largest conductance (Higham, *Accuracy
// and Stability of Numerical Algorithms*, 2nd ed., theorem 9.3). A fixed `gmin` of 1e-12 S is no larger than the
// rounding behind a closed breaker's 2e4 S, and the pivot came out exactly zero; a shunt of 1e-10 of the node's
// own conductance stays six orders above it, and an electric node's 1e-13 between two and three.
//
// In a domain whose quantity is conserved (`Domain::conserves`: oil, fuel, coolant, heat) the shunts are in the matrix
// alone, never in the residual or its right-hand side: they shape Newton's step, not the equations it solves, so a
// converged node's own flows balance and nothing drains into the reference. Stamped
// into both, the solution balanced each node against its shunt, and an isolated system lost `g x` a step: an
// isolated pair of heat capacities 1e-10 of its heat a step, a crane's sealed oil 4.5e-9 of itself in 1,000 steps
// (spike N, `docs/research/spikes/net-RESULTS.md`). A node a shunt alone joins to the reference floats as it should:
// its residual reads no flow there.

/// Iterations in which a step a junction limited is taken whole ([`Limit::Junction`]); after them the line
/// search guards it as any other, so two junctions that would hand a step back and forth cannot cycle for good.
const WHOLE_LIMITED_STEPS: u32 = 10;

/// The scaled residual (in multiples of each node's tolerance) past which a linear step is taken to have crossed a
/// switching inside it and is finished by Newton's method. Measured on scene A's crane (10 s): at 1e3 nine of its 17
/// parts fell back every step and nothing was gained; at 1e7 one a step, and the boom held; at 1e9 the shipping
/// physics lost the boom's hold at 4 s. 1e6 keeps a hundredfold margin under the failure.
pub(crate) const LINEAR_ACCEPT: f64 = 1e6;
/// A Newton solve stops, unconverged, once [`STALL`] iterations in a row have not brought its best residual below
/// [`STALL_GAIN`] of itself: it has met a fold or a cycle, not a root, and short steps (`network::substep`) take it
/// from there. Measured over the fleet's 10 s (scene B, 801,658 solves of its 20 cranes' networks; decisions §47):
/// of the solves that converged, the longest such run was 24 iterations but for one of 57 (that one now takes short
/// steps, as a failed solve does); of the 26 that failed at the 100-iteration limit, the shortest was 31, every one
/// stuck on a plateau or a two-point cycle from its first ten iterations. A solve stalled within tolerance
/// evaluates its linear elements' flows afresh from then on and stalls once more before it stops: there their
/// rounding can be what moves the step (issue #94); far outside tolerance it cannot be. A failure is
/// detected when a Newton iteration ceases to reduce the residual norm materially (Kelley, *Solving Nonlinear
/// Equations with Newton's Method*, SIAM 2003, section 1.9; Deuflhard, *Newton Methods for Nonlinear Problems*, 2004,
/// section 3.2's monotonicity test).
const STALL: u32 = 25;
/// See [`STALL`].
const STALL_GAIN: f64 = 0.9;
/// Step fractions tried by the line search.
const FRACTIONS: [f64; 6] = [1.0, 0.5, 0.25, 0.125, 0.0625, 0.03125];

/// The work a component's solves did since the profile last took it (`kn_math::profile`).
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Counts {
    pub(crate) solves: u64,
    pub(crate) iterations: u64,
    /// Passes over its elements: each stamp, a line search's trials included.
    pub(crate) stamps: u64,
    pub(crate) factorisations: u64,
    /// Line-search trials past the whole step.
    pub(crate) trials: u64,
    /// Short steps (`network::substep`).
    pub(crate) substeps: u64,
}

/// What a component's solve reads from the network around it.
#[derive(Clone, Copy)]
pub(crate) struct Around<'a, S: Scalar> {
    /// Every element of the network, by its global index.
    pub(crate) all: &'a [Box<dyn Element<S>>],
    pub(crate) ctx: &'a Ctx,
    pub(crate) max_iterations: u32,
    /// Whether its solve keeps what exact latency needs (`Settings::latency`, `network/latency.rs`).
    pub(crate) latency: bool,
    /// Whether a linear part's solve keeps the residual it found at its answer for the commit's check, which would
    /// find the same number by evaluating every element again at the same potentials. Off for short steps, whose
    /// residual is over a shorter step than the commit's.
    pub(crate) lean: bool,
    /// Whether a radial part may take the radial path (`Settings::radial`, `component/radial.rs`). Off for short steps.
    pub(crate) radial: bool,
    /// Whether each part takes one linear solve and no Newton loop (`Settings::linear`).
    pub(crate) linear: bool,
}

impl<'a, S: Scalar> Around<'a, S> {
    /// A whole step's solve or commit.
    pub(crate) fn new(all: &'a [Box<dyn Element<S>>], ctx: &'a Ctx, settings: &crate::Settings) -> Self {
        Self {
            all,
            ctx,
            max_iterations: settings.max_iterations,
            latency: settings.latency,
            lean: true,
            radial: settings.radial,
            linear: settings.linear,
        }
    }

    /// A short step's solve, or a refactorisation for the ports' lines: nothing kept for the commit or for latency.
    pub(crate) fn plain(all: &'a [Box<dyn Element<S>>], ctx: &'a Ctx, max_iterations: u32) -> Self {
        Self { all, ctx, max_iterations, latency: false, lean: false, radial: false, linear: false }
    }
}

/// A connected part of a network.
pub(crate) struct Component<S: Scalar> {
    /// Each unknown's node in the network: local unknown `k` is node `nodes[k]`.
    pub(crate) nodes: Vec<usize>,
    /// Each local node's domain; index 0 is the reference.
    pub(crate) domains: Vec<Domain>,
    /// Its elements' indices in the network, in the network's order.
    pub(crate) elements: Vec<usize>,
    /// Each element's terminals as local nodes (0 the reference).
    pub(crate) terms: Vec<Vec<usize>>,
    /// Each element's matrix entries' slots in `lu` (row-major over its terminals, `usize::MAX` where a terminal is
    /// the reference), and each unknown's diagonal slot.
    pub(crate) slots: Vec<Vec<usize>>,
    pub(crate) diagonal: Vec<usize>,
    pub(crate) lu: Lu<S>,
    /// Each local node's potential; `x[0]` is the reference's zero.
    pub(crate) x: Vec<S>,
    /// Each nonlinear element's terminal potentials where it was last linearised, for its step limit
    /// ([`Element::limit`]); empty for an element not yet linearised.
    pub(crate) linearised: Vec<Vec<S>>,
    /// The same as a stamp finds them, kept as `linearised` only when its point is taken: a line search's trial
    /// limits from the last point taken, not from the trial before it.
    trial: Vec<Vec<S>>,
    /// Each unknown's shunt to the reference at the last stamp (`gmin` scaled to its diagonal).
    pub(crate) shunts: Vec<f64>,
    /// Whether any of its elements' ports has been given a motion (its Jacobian is then needed factorised).
    pub(crate) ports: bool,
    /// The scaled residual at the present potentials, when the last Newton step left it known (its last stamp was at
    /// them) and nothing has moved them since.
    pub(crate) residual_here: Option<f64>,
    /// The linear elements' part of this solve's stamps, from its first (see [`Linear`]), and whether the last stamp
    /// took its flows from it.
    linear: Linear<S>,
    /// Whether `linear` holds this solve's linear stamps.
    linear_kept: bool,
    cached: bool,
    /// Whether a junction whose limit is its damping limited its step at the last stamp ([`Limit::Junction`]).
    limited: bool,
    /// In a linearly implicit step, whether this part's one solve left its laws out of balance past
    /// [`LINEAR_ACCEPT`] (a valve switching inside the step) and Newton's method finished it: it then commits from its
    /// potentials, as a Newton step does, not along its linearisation.
    pub(crate) newton: bool,
    /// Whether its next Newton solve is a commit's check: one that stops at its first point if the residual there is
    /// within tolerance, as the check would have, so the check's evaluation of every element is not made twice.
    pub(crate) checking: bool,
    /// Whether any of its elements is nonlinear, once found.
    nonlinear: Option<bool>,
    /// Its potentials where the step's solve began, and whether its last Newton solve converged
    /// (`network::substep`).
    pub(crate) start: Vec<S>,
    pub(crate) converged: bool,
    /// Its last Newton solve's residual, as a multiple of the tolerance (infinite if its matrix could not be
    /// factorised).
    pub(crate) residual: f64,
    /// The length of the last of the shorter steps its elements were stepped in, when the step's own length had no
    /// root its Newton's method reached: they commit over it (`network::substep`).
    pub(crate) commit_dt: Option<f64>,
    /// Its work, for the profile.
    pub(crate) counts: Counts,
    /// Whether its next solve may be skipped: its last solve left it where it was and nothing it reads has changed
    /// since (exact latency, `network/latency.rs`).
    pub(crate) latent_ready: bool,
    /// The step and frequency its last solve had (latency).
    pub(crate) latent_ctx: Option<Ctx>,
    /// Whether this step's solve was skipped (latency).
    pub(crate) skipped: bool,
    /// Whether the last `newton_where` left it alone: skipped, or a commit's check with its residual known within
    /// tolerance. Its potentials are the network's already, so it is not scattered.
    pub(crate) idle: bool,
    /// Whether an element of it was handed out to change since its last solve: it is solved first (`newton.rs`).
    pub(crate) hot: bool,
    /// Whether the last `newton_where` ran its Newton's method.
    pub(crate) picked: bool,
    /// Its last Newton solve's iterations: its cost for the order parts are solved in, and whether it rested.
    pub(crate) last_iterations: u32,
    /// Steps left before it is tracked again after a commit changed one of its stamps, and the next such wait,
    /// doubling to a limit (latency).
    pub(crate) cooldown: u32,
    pub(crate) backoff: u32,
    /// Its whole residual's fingerprint found afresh when it was last marked ready to be skipped, for the latency
    /// check (`Settings::check`, [`Component::residual_print`]).
    pub(crate) checked: Option<u64>,
    /// Whether its last Newton solve left its junctions' linearisation points as they were (latency).
    pub(crate) stable_points: bool,
    /// Solves in a row since anything it reads last changed (latency).
    pub(crate) calm: u32,
    /// Its last two Newton solves' residuals, as multiples of the tolerance (latency): a linear part's
    /// refinement has stagnated when the newer is not below half the older.
    pub(crate) residuals: [f64; 2],
    /// Each element's `nonlinear`, found once.
    nl_flags: Vec<bool>,
    /// Its forest, if it is radial, and the radial solve's buffers (`radial.rs`); the solves the radial path made and
    /// those it handed to the general solver, since the part was made.
    radial: Option<radial::Plan>,
    radial_work: radial::Work<S>,
    pub(crate) radial_solves: u64,
    pub(crate) radial_fallbacks: u64,
    /// Buffers reused by every stamp and iteration, so a solve allocates nothing after its first.
    work: Work<S>,
}

/// A component's reused buffers.
#[derive(Default)]
struct Work<S: Scalar> {
    /// The diagonal and the flows into each node, summed by a stamp.
    diag: Vec<S>,
    sums: Vec<S>,
    /// The potentials' move since the linear stamps, and the linear flows' change along it.
    moved: Vec<S>,
    change: Vec<S>,
    /// One element's terminal potentials, flows and Jacobian; its potentials before limiting; its flows and Jacobian
    /// at those.
    v: Vec<S>,
    f: Vec<S>,
    j: Vec<S>,
    before: Vec<S>,
    fx: Vec<S>,
    jx: Vec<S>,
    /// Newton's step being found, and the last point stepped from with its step.
    step: Vec<S>,
    from: Vec<S>,
    last_step: Vec<S>,
}

/// The linear elements' part of one solve's stamps. A linear element's Jacobian is fixed through a solve and its
/// flows are affine in the potentials, `f(x) = f(x₀) + J (x − x₀)`, so its stamp at the solve's first potentials
/// `x₀` serves every later Newton iteration and line-search trial: their matrix starts from the linear elements'
/// summed entries and their flows from one sparse product, and only the nonlinear elements are evaluated again. A
/// harness of 15,000 elements, a fifth of them nonlinear, took three iterations a step and spent most of its
/// network time stamping the same lamps and cables.
///
/// The carried flows keep the rounding of those at `x₀`: where they were far larger than at the answer, what is left
/// after they cancel can outweigh the answer's own residual. In a fuzzed circuit (seed 200014; reduced, a 12 V lamp
/// across 48 cells, test `a_floating_circuit_with_a_lamp_across_its_cells_converges_every_step`) the carried flows
/// differed from those evaluated afresh by up to 7e-4 of the tolerance, against a residual of 1e-4 to 6e-4; through
/// the floating nodes' gigohm paths that moved its Newton steps 80 to 400 times their tolerance, and it ran out its
/// iterations. So a solve whose residual is within tolerance while its step is not stamps its linear elements again,
/// from where it is.
#[derive(Default)]
struct Linear<S: Scalar> {
    /// Their summed matrix entries, as [`Lu::values`] stores them.
    values: Vec<S>,
    /// Their summed diagonal, each unknown's.
    diagonal: Vec<S>,
    /// Their flows into each local node at `x`, and `x`.
    sums: Vec<S>,
    x: Vec<S>,
}

impl<S: Scalar> Component<S> {
    /// A component of `nodes` (sorted network indices) and `elements`, `local` mapping each network node to its
    /// local index (0 for the reference).
    pub(crate) fn new(
        nodes: Vec<usize>,
        elements: Vec<usize>,
        all: &[Box<dyn Element<S>>],
        domains: &[Domain],
        local: &[usize],
    ) -> Self {
        // Which elements are nonlinear, found once, so a stamp does not reach every element to ask.
        let nl_flags: Vec<bool> = elements.iter().map(|&g| all.get(g).is_some_and(|e| e.nonlinear())).collect();
        let terms: Vec<Vec<usize>> = elements
            .iter()
            .map(|&g| {
                all.get(g).map_or_else(Vec::new, |e| {
                    e.terminals().iter().map(|t| local.get(t.0).copied().unwrap_or(0)).collect()
                })
            })
            .collect();
        let mut pairs = Vec::new();
        for t in &terms {
            for &a in t.iter().filter(|&&a| a != 0) {
                for &b in t.iter().filter(|&&b| b != 0) {
                    pairs.push((a - 1, b - 1));
                }
            }
        }
        let lu = Lu::symbolic(nodes.len(), &pairs);
        let slots = terms
            .iter()
            .map(|t| {
                t.iter()
                    .flat_map(|&a| t.iter().map(move |&b| (a, b)))
                    .map(|(a, b)| if a == 0 || b == 0 { None } else { lu.slot(a - 1, b - 1) }.unwrap_or(usize::MAX))
                    .collect()
            })
            .collect();
        let diagonal = (0..nodes.len()).map(|i| lu.slot(i, i).unwrap_or(usize::MAX)).collect();
        let radial = radial::plan(nodes.len(), &elements, all, &terms, &nl_flags);
        let mut local_domains = vec![Domain::Electric];
        local_domains.extend(nodes.iter().map(|&n| domains.get(n).copied().unwrap_or(Domain::Electric)));
        Self {
            x: vec![S::ZERO; nodes.len() + 1],
            linearised: vec![Vec::new(); elements.len()],
            trial: vec![Vec::new(); elements.len()],
            nodes,
            domains: local_domains,
            elements,
            terms,
            slots,
            diagonal,
            lu,
            shunts: Vec::new(),
            ports: false,
            residual_here: None,
            linear: Linear::default(),
            linear_kept: false,
            cached: false,
            limited: false,
            checking: false,
            newton: false,
            nonlinear: None,
            start: Vec::new(),
            converged: true,
            residual: 0.0,
            commit_dt: None,
            counts: Counts::default(),
            latent_ready: false,
            latent_ctx: None,
            skipped: false,
            idle: false,
            hot: false,
            picked: false,
            last_iterations: 0,
            cooldown: 0,
            backoff: 1,
            checked: None,
            stable_points: true,
            calm: 0,
            residuals: [f64::INFINITY; 2],
            nl_flags,
            radial,
            radial_work: radial::Work::default(),
            radial_solves: 0,
            radial_fallbacks: 0,
            work: Work::default(),
        }
    }

    /// Something it reads changed: it is solved, and counts its solves again (latency).
    pub(crate) fn unready(&mut self) {
        self.latent_ready = false;
        self.calm = 0;
    }

    /// Takes its potentials from the network's.
    pub(crate) fn gather(&mut self, x: &[S]) {
        for (xi, &n) in self.x.iter_mut().skip(1).zip(&self.nodes) {
            *xi = x.get(n).copied().unwrap_or(S::ZERO);
        }
    }

    /// Puts its potentials into the network's.
    pub(crate) fn scatter(&self, x: &mut [S]) {
        for (&xi, &n) in self.x.iter().skip(1).zip(&self.nodes) {
            if let Some(g) = x.get_mut(n) {
                *g = xi;
            }
        }
    }

    /// The largest conservation error at the present potentials, scaled by each node's tolerance, from the
    /// elements' own flows (the shunts are the matrix's alone).
    pub(crate) fn scaled_residual(&mut self, around: Around<'_, S>) -> f64 {
        let w = &mut self.work;
        w.sums.clear();
        w.sums.resize(self.x.len(), S::ZERO);
        for (&g, t) in self.elements.iter().zip(&self.terms) {
            let Some(e) = around.all.get(g) else { continue };
            evaluate_at(&self.x, e.as_ref(), around.ctx, t, (&mut w.v, &mut w.f, &mut w.j));
            add_flows(&mut w.sums, t, &w.f);
        }
        let mut residual = 0.0;
        for (i, (d, s)) in self.domains.iter().zip(&w.sums).enumerate().skip(1) {
            let shunt = if d.conserves() { 0.0 } else { self.shunts.get(i - 1).copied().unwrap_or_else(|| d.gmin()) };
            let sum = *s + S::real(shunt) * self.x.get(i).copied().unwrap_or(S::ZERO);
            residual = kn_math::det::max(residual, sum.magnitude() / d.flow_tolerance());
        }
        residual
    }

    /// A fingerprint of its whole residual at the present potentials: every node's sum of its elements' flows, bit
    /// for bit (FNV-1a over their bits), for the latency check (`network/latency.rs`). The largest scaled residual alone
    /// missed a change at any node but the largest's (the round 20 review, finding 3).
    pub(crate) fn residual_print(&mut self, around: Around<'_, S>) -> u64 {
        let w = &mut self.work;
        w.sums.clear();
        w.sums.resize(self.x.len(), S::ZERO);
        for (&g, t) in self.elements.iter().zip(&self.terms) {
            let Some(e) = around.all.get(g) else { continue };
            evaluate_at(&self.x, e.as_ref(), around.ctx, t, (&mut w.v, &mut w.f, &mut w.j));
            add_flows(&mut w.sums, t, &w.f);
        }
        let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
        for s in w.sums.iter().skip(1) {
            for part in s.parts() {
                for byte in part.to_bits().to_le_bytes() {
                    hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3);
                }
            }
        }
        hash
    }

    /// Stamps its elements at the present potentials and factorises the matrix, for its ports' lines where its
    /// potentials came from elsewhere than its own last Newton iteration (`network::substep`).
    pub(crate) fn refactor(&mut self, around: Around<'_, S>) {
        self.linear_kept = false;
        let mut lu = core::mem::replace(&mut self.lu, Lu::symbolic(0, &[]));
        let mut b = core::mem::take(&mut self.work.step);
        self.residual_here = Some(self.stamp(&mut lu, around, false, &mut b));
        self.counts.factorisations += 1;
        if lu.factor().is_err() {
            self.residual_here = None;
        }
        self.work.step = b;
        self.lu = lu;
    }

    /// Whether any of its elements is nonlinear, if known.
    pub(crate) fn known_nonlinear(&self) -> Option<bool> {
        self.nonlinear
    }

    /// Whether any of its elements is nonlinear.
    pub(crate) fn is_nonlinear(&mut self, around: Around<'_, S>) -> bool {
        let all = around.all;
        *self.nonlinear.get_or_insert_with(|| self.elements.iter().any(|&g| all.get(g).is_some_and(|e| e.nonlinear())))
    }

    /// Newton's method from the present potentials.
    pub(crate) fn newton(&mut self, around: Around<'_, S>) -> Result<Report, SolveError> {
        self.residual_here = None;
        self.linear_kept = false;
        let nonlinear = self.is_nonlinear(around);
        let mut lu = core::mem::replace(&mut self.lu, Lu::symbolic(0, &[]));
        let mut report = Report { unknowns: lu.len(), stored: lu.stored(), ..Report::default() };
        let result = if self.radial_newton(around, &mut report) {
            Ok(())
        } else {
            self.iterate(&mut lu, nonlinear, around, &mut report)
        };
        // Whether its junctions' points are where they were: each stamp's points are swapped in as it is taken
        // (`evaluate`), so after a solve of one iteration `trial` holds those from before it. Only such a solve can
        // leave a part latent, and a copy taken before each solve cost a harness's 44 parts 15,000 allocations a step.
        self.stable_points = !(around.latency && nonlinear) || report.iterations <= 1 && self.linearised == self.trial;
        self.lu = lu;
        self.converged = result.as_ref().is_ok_and(|()| report.converged);
        self.last_iterations = report.iterations;
        self.residuals = [self.residuals[1], if result.is_ok() { report.residual } else { f64::INFINITY }];
        self.residual = if result.is_ok() { report.residual } else { f64::INFINITY };
        self.counts.solves += 1;
        self.counts.iterations += u64::from(report.iterations);
        result.map(|()| report)
    }

    fn iterate(
        &mut self,
        lu: &mut Lu<S>,
        nonlinear: bool,
        around: Around<'_, S>,
        report: &mut Report,
    ) -> Result<(), SolveError> {
        if !nonlinear {
            report.iterations = 1;
            let mut step = core::mem::take(&mut self.work.step);
            self.stamp(lu, around, false, &mut step);
            self.counts.factorisations += 1;
            lu.factor()?;
            lu.solve(&mut step);
            for (xi, &s) in self.x.iter_mut().skip(1).zip(&step) {
                *xi += s;
            }
            self.work.step = step;
            report.residual = self.scaled_residual(around);
            report.converged = report.residual <= 1.0;
            // The residual just found is the one at the answer, which the commit's check would find again by
            // evaluating every element at the same potentials (bit for bit).
            if around.lean {
                self.residual_here = Some(report.residual);
            }
            return Ok(());
        }
        if around.linear && !self.newton && self.linear_step(lu, around, report)? {
            return Ok(());
        }
        // The residual at the last point stepped from (`work.from`, by `work.last_step`), once there is one.
        let mut last: Option<f64> = None;
        // Whether the linear elements are evaluated afresh at every stamp from here on (below).
        let mut fresh = false;
        let checking = core::mem::take(&mut self.checking);
        // The best residual yet and the iterations since it last fell below `STALL_GAIN` of itself ([`STALL`]).
        let (mut best, mut stalled) = (f64::INFINITY, 0);
        for it in 1..=around.max_iterations {
            report.iterations = it;
            let mut step = core::mem::take(&mut self.work.step);
            let r = self.evaluate(lu, last, it, around, &mut step);
            report.residual = r;
            // A commit's check: within tolerance where the motion left it, so nothing is solved.
            if checking && it == 1 && r <= 1.0 {
                report.iterations = 0;
                report.converged = true;
                self.residual_here = Some(r);
                self.work.step = step;
                return Ok(());
            }
            self.counts.factorisations += 1;
            let factored = lu.factor();
            if let Err(e) = factored {
                self.work.step = step;
                return Err(e);
            }
            lu.solve(&mut step);
            let small = step
                .iter()
                .zip(self.x.iter().skip(1))
                .zip(self.domains.iter().skip(1))
                .all(|((&s, &x), d)| s.magnitude() <= d.potential_tolerance() + 1e-9 * (x + s).magnitude());
            // Converged here: every node's law holds within tolerance, and Newton's step from here, found with the
            // factorisation just made, moves no node beyond it. Confirming it by a stamp after taking that step
            // cost one more evaluation of every element each solve, a quarter of a hydraulic step's. The ports'
            // lines are solved with this Jacobian, at the answer itself (`linearise_ports`).
            if small && r <= 1.0 {
                report.converged = true;
                self.residual_here = Some(r);
                self.work.step = step;
                return Ok(());
            }
            // Within tolerance but still stepping, on linear flows carried from the solve's first point: their
            // rounding there may be what moves it ([`Linear`]), so the next stamp evaluates them again. Late in the
            // budget, every stamp after it does too: on an ill-conditioned circuit the cached and the fresh flows'
            // roundings took turns, each moving the step back past tolerance, until the limit ran out (issue #94;
            // the fallback of the DC-harness spike, `kinetic-research/spikes/elec-c`).
            if r <= 1.0 && self.cached {
                fresh |= it >= around.max_iterations - around.max_iterations / 5;
                self.linear_kept = false;
            } else if fresh {
                self.linear_kept = false;
            }
            // Not converged here: stop if it has stalled ([`STALL`]).
            if r < best * STALL_GAIN {
                (best, stalled) = (r, 0);
            } else {
                stalled += 1;
            }
            if stalled >= STALL {
                if !fresh && best <= 1.0 {
                    (fresh, stalled) = (true, 0);
                    self.linear_kept = false;
                } else {
                    self.work.step = step;
                    break;
                }
            }
            self.work.from.clone_from(&self.x);
            for (xi, &s) in self.x.iter_mut().skip(1).zip(&step) {
                *xi += s;
            }
            self.work.step = core::mem::replace(&mut self.work.last_step, step);
            last = Some(r);
        }
        report.residual = self.scaled_residual(around);
        Ok(())
    }

    /// The largest conservation error after a linear step `dx`, reusing the linear elements' cached stamp
    /// (`f_lin(x₀ + dx) = f_lin(x₀) + J_lin dx`) and evaluating only the nonlinear elements.
    fn scaled_residual_after_linear(&mut self, lu: &Lu<S>, dx: &[S], around: Around<'_, S>) -> f64 {
        let (linear, w) = (&self.linear, &mut self.work);
        w.sums.clone_from(&linear.sums);
        w.change.clear();
        w.change.resize(lu.len(), S::ZERO);
        lu.multiply(&linear.values, dx, &mut w.change);
        for (s, &d) in w.sums.iter_mut().skip(1).zip(&w.change) {
            *s += d;
        }
        for ((&g, t), &is_nl) in self.elements.iter().zip(&self.terms).zip(&self.nl_flags) {
            if !is_nl {
                continue;
            }
            let Some(e) = around.all.get(g) else { continue };
            evaluate_at(&self.x, e.as_ref(), around.ctx, t, (&mut w.v, &mut w.f, &mut w.j));
            add_flows(&mut w.sums, t, &w.f);
        }
        let mut residual = 0.0;
        for (i, (d, s)) in self.domains.iter().zip(&w.sums).enumerate().skip(1) {
            let shunt = if d.conserves() { 0.0 } else { self.shunts.get(i - 1).copied().unwrap_or_else(|| d.gmin()) };
            let sum = *s + S::real(shunt) * self.x.get(i).copied().unwrap_or(S::ZERO);
            residual = kn_math::det::max(residual, sum.magnitude() / d.flow_tolerance());
        }
        residual
    }

    /// The linear step's one solve (`Settings::linear`): stamped at the step's start, factorised, solved and taken
    /// whole, with no line search (Steihaug and Wolfbrandt 1979). Its residual at the end is found, and if it is past
    /// [`LINEAR_ACCEPT`] the part is marked for Newton's method and `false` returned; otherwise `true`.
    fn linear_step(&mut self, lu: &mut Lu<S>, around: Around<'_, S>, report: &mut Report) -> Result<bool, SolveError> {
        report.iterations = 1;
        let mut step = core::mem::take(&mut self.work.step);
        let r = self.evaluate(lu, None, 1, around, &mut step);
        self.counts.factorisations += 1;
        let factored = lu.factor();
        if let Err(e) = factored {
            self.work.step = step;
            return Err(e);
        }
        lu.solve(&mut step);
        for (xi, &s) in self.x.iter_mut().skip(1).zip(&step) {
            *xi += s;
        }
        // The plan's guard on switching (step rejection): a valve or junction that changed state inside the step
        // leaves its part's laws out of balance at the step's end by far more than the linearisation's own error, and
        // Newton finishes that part from here.
        let after = if self.linear_kept {
            self.scaled_residual_after_linear(lu, &step, around)
        } else {
            self.scaled_residual(around)
        };
        self.work.step = step;
        if after > LINEAR_ACCEPT {
            self.newton = true;
            return Ok(false);
        }
        report.residual = r.max(after);
        report.converged = true;
        Ok(true)
    }

    /// Stamps at the present potentials and returns the right-hand side and the residual there. If they came by a
    /// step from `last` and raised the residual, the step is halved (back to [`FRACTIONS`]' smallest) until it does
    /// not: a backtracking line search (see the module's documentation) whose trials are the next stamps
    /// themselves, so each costs one evaluation of the elements, not a residual's and then a stamp's.
    ///
    /// Each trial limits its junctions from the last point taken (see `trial`): when each trial limited from the one
    /// before, a junction floating behind a relay just closed, limited at its first stamp to near its answer, was
    /// walked up by the trials to 1.4 V, and two points followed each other for all 40 iterations (issue #45).
    fn evaluate(&mut self, lu: &mut Lu<S>, last: Option<f64>, it: u32, around: Around<'_, S>, b: &mut Vec<S>) -> f64 {
        let mut r = self.stamp(lu, around, true, b);
        let Some(r0) = last else {
            core::mem::swap(&mut self.linearised, &mut self.trial);
            return r;
        };
        // A step that leaves every node within tolerance is taken whole: at a residual of rounding size the search
        // would otherwise halve the step on a floating node (behind a switch just opened) until it ran out. So is a
        // step a junction limited ([`Limit::Junction`]).
        let (from, step) = (core::mem::take(&mut self.work.from), core::mem::take(&mut self.work.last_step));
        for &a in FRACTIONS.iter().skip(1) {
            if r < r0 || r <= 1.0 || !r0.is_finite() || (self.limited && it <= WHOLE_LIMITED_STEPS) {
                break;
            }
            for ((xi, &x0), &s) in self.x.iter_mut().skip(1).zip(from.iter().skip(1)).zip(&step) {
                *xi = x0 + S::real(a) * s;
            }
            r = self.stamp(lu, around, true, b);
            self.counts.trials += 1;
        }
        (self.work.from, self.work.last_step) = (from, step);
        core::mem::swap(&mut self.linearised, &mut self.trial);
        r
    }

    /// The linear elements' stamps at the present potentials ([`Linear`]), `lu` left holding them; their matrix and
    /// potentials are kept for the solve's later stamps only if `keep`.
    fn stamp_linear(&mut self, lu: &mut Lu<S>, around: Around<'_, S>, keep: bool) {
        lu.clear();
        let (lin, w) = (&mut self.linear, &mut self.work);
        lin.diagonal.clear();
        lin.diagonal.resize(lu.len(), S::ZERO);
        lin.sums.clear();
        lin.sums.resize(self.x.len(), S::ZERO);
        for ((&g, t), slots) in self.elements.iter().zip(&self.terms).zip(&self.slots) {
            let Some(e) = around.all.get(g).filter(|e| !e.nonlinear()) else { continue };
            evaluate_at(&self.x, e.as_ref(), around.ctx, t, (&mut w.v, &mut w.f, &mut w.j));
            add_flows(&mut lin.sums, t, &w.f);
            let n = t.len();
            for (r, &row) in t.iter().enumerate().filter(|&(_, &row)| row != 0) {
                for (c, &col) in t.iter().enumerate() {
                    let jrc = w.j.get(r * n + c).copied().unwrap_or(S::ZERO);
                    if col != 0 {
                        lu.add_at(slots.get(r * n + c).copied().unwrap_or(usize::MAX), jrc);
                    }
                    if col == row
                        && let Some(d) = lin.diagonal.get_mut(row - 1)
                    {
                        *d += jrc;
                    }
                }
            }
        }
        if keep {
            lin.values.clear();
            lin.values.extend_from_slice(lu.values());
            lin.x.clone_from(&self.x);
        }
    }

    /// Stamps every element's Jacobian at the present potentials into the matrix, writes the right-hand side of
    /// Newton's step, `J Δx = −F(x)`, into `b`, and returns the scaled residual there from the same evaluations. In
    /// this form a linear element's stamp is its Jacobian and its flows alone (no `J v` product a matrix entry), and
    /// a linear network's step is an iterative refinement of the last answer. A junction that limited its step adds
    /// `J (x − v)` for the potentials `v` it was stamped at. The linear elements are stamped once a solve
    /// ([`Linear`]) when `keep`, as Newton's iterations do; a linear component's one stamp keeps nothing.
    fn stamp(&mut self, lu: &mut Lu<S>, around: Around<'_, S>, keep: bool, b: &mut Vec<S>) -> f64 {
        self.counts.stamps += 1;
        let kept = self.linear_kept;
        if kept {
            lu.set_values(&self.linear.values);
        } else {
            self.stamp_linear(lu, around, keep);
        }
        self.cached = kept;
        let (linear, w) = (&self.linear, &mut self.work);
        w.diag.clone_from(&linear.diagonal);
        w.sums.clone_from(&linear.sums);
        if kept {
            // The linear flows here: those at the first potentials and the change since, `J (x − x₀)`.
            w.moved.clear();
            w.moved.extend(self.x.iter().zip(&linear.x).skip(1).map(|(&x, &x0)| x - x0));
            w.change.clear();
            w.change.resize(lu.len(), S::ZERO);
            lu.multiply(&linear.values, &w.moved, &mut w.change);
            for (s, &d) in w.sums.iter_mut().skip(1).zip(&w.change) {
                *s += d;
            }
        }
        b.clear();
        b.extend(w.sums.iter().skip(1).map(|&s| S::ZERO - s));
        self.limited = false;
        let flags = &self.nl_flags;
        let parts =
            self.elements.iter().zip(&self.terms).zip(self.linearised.iter().zip(&mut self.trial)).zip(&self.slots);
        for (k, (((&g, t), (last, trial)), slots)) in parts.enumerate() {
            let Some(e) = around.all.get(g).filter(|_| flags.get(k).copied().unwrap_or(false)) else { continue };
            let n = t.len();
            let from = fixed::From { ctx: around.ctx, x: &self.x, terms: t, slots, last };
            let into = &mut fixed::Into { lu, diag: &mut w.diag, sums: &mut w.sums, b, limited: &mut self.limited };
            // The common sizes are stamped on the stack, with the same arithmetic (`fixed.rs`).
            let false = fixed::stamp_any(e.as_ref(), &from, trial, into) else { continue };
            w.v.clear();
            w.v.extend(t.iter().map(|&k| self.x.get(k).copied().unwrap_or(S::ZERO)));
            // A junction that limits its step is stamped where it limited to, and its flows at `x` itself are
            // evaluated again for the residual.
            let limiting = e.limiting();
            let mut at_x = false;
            if limiting != Limit::None && last.len() == n {
                w.before.clear();
                w.before.extend_from_slice(&w.v);
                e.limit(last, &mut w.v);
                at_x = w.v != w.before;
                self.limited |= at_x && limiting == Limit::Junction;
            }
            if limiting != Limit::None {
                trial.clone_from(&w.v);
            }
            zeroed(&mut w.f, n);
            zeroed(&mut w.j, n * n);
            e.eval(around.ctx, &w.v, &mut w.f, &mut w.j);
            if at_x {
                zeroed(&mut w.fx, n);
                zeroed(&mut w.jx, n * n);
                e.eval(around.ctx, &w.before, &mut w.fx, &mut w.jx);
                add_flows(&mut w.sums, t, &w.fx);
            } else {
                add_flows(&mut w.sums, t, &w.f);
            }
            for (r, &row) in t.iter().enumerate() {
                if row == 0 {
                    continue;
                }
                let mut rhs = S::ZERO - w.f.get(r).copied().unwrap_or(S::ZERO);
                for (c, &col) in t.iter().enumerate() {
                    let jrc = w.j.get(r * n + c).copied().unwrap_or(S::ZERO);
                    if at_x {
                        let moved =
                            w.before.get(c).copied().unwrap_or(S::ZERO) - w.v.get(c).copied().unwrap_or(S::ZERO);
                        rhs -= jrc * moved;
                    }
                    if col != 0 {
                        lu.add_at(slots.get(r * n + c).copied().unwrap_or(usize::MAX), jrc);
                    }
                    if col == row
                        && let Some(d) = w.diag.get_mut(row - 1)
                    {
                        *d += jrc;
                    }
                }
                if let Some(bi) = b.get_mut(row - 1) {
                    *bi += rhs;
                }
            }
        }
        self.linear_kept = keep;
        self.shunts.clear();
        let mut residual = 0.0;
        for (i, (d, y)) in self.domains.iter().skip(1).zip(&w.diag).enumerate() {
            let shunt = d.gmin() + d.shunt_per_diagonal() * y.magnitude();
            self.shunts.push(shunt);
            lu.add_at(self.diagonal.get(i).copied().unwrap_or(usize::MAX), S::real(shunt));
            let leak =
                if d.conserves() { S::ZERO } else { S::real(shunt) * self.x.get(i + 1).copied().unwrap_or(S::ZERO) };
            let sum = w.sums.get(i + 1).copied().unwrap_or(S::ZERO) + leak;
            residual = kn_math::det::max(residual, sum.magnitude() / d.flow_tolerance());
            if let Some(bi) = b.get_mut(i) {
                *bi -= leak;
            }
        }
        residual
    }
}

/// Adds an element's terminal flows to its nodes' sums.
fn add_flows<S: Scalar>(sums: &mut [S], terms: &[usize], flows: &[S]) {
    for (&k, &fi) in terms.iter().zip(flows) {
        if let Some(s) = sums.get_mut(k) {
            *s += fi;
        }
    }
}

/// One element's flows and Jacobian at the potentials `x`, into `(v, f, j)`: its terminal potentials, flows and
/// Jacobian.
fn evaluate_at<S: Scalar>(
    x: &[S],
    e: &dyn Element<S>,
    ctx: &Ctx,
    t: &[usize],
    (v, f, j): (&mut Vec<S>, &mut Vec<S>, &mut Vec<S>),
) {
    let n = t.len();
    v.clear();
    v.extend(t.iter().map(|&k| x.get(k).copied().unwrap_or(S::ZERO)));
    zeroed(f, n);
    zeroed(j, n * n);
    e.eval(ctx, v, f, j);
}

/// `v` set to `n` zeros, keeping its allocation.
fn zeroed<S: Scalar>(v: &mut Vec<S>, n: usize) {
    v.clear();
    v.resize(n, S::ZERO);
}
