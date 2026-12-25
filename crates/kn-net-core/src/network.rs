//! A network: nodes, the elements between them, and the solve that ties them.

mod component;
mod finish;
mod group;
mod keep;
mod latency;
mod newton;
mod ports;
mod response;
mod save;
mod shares;
mod substep;

use crate::Scalar;
use crate::element::{Ctx, Domain, Element, Handle, Node, Store};
use component::{Around, Component};
pub use group::PortGroup;
use kn_sparse::SolveError;
use kn_units::{RadiansPerSecond, Seconds};
pub use shares::PortRates;

/// Elements committed by one task at least: a lamp's commit is a few hundred nanoseconds, so a task is tens of
/// microseconds (512 left a harness's commit on a few threads; the AC-grid spike, `kinetic-research/spikes/elec`).
const COMMITS_PER_TASK: usize = 128;

/// How a network is solved.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Settings {
    /// Newton iterations allowed per step.
    pub max_iterations: u32,
    /// Exact latency: a part whose inputs did not change since a solve that left its potentials where they were is not
    /// solved again, and its elements whose commit is a function of their potentials alone do not commit again
    /// (`network/latency.rs`). On by default; off, every part is solved every step.
    pub latency: bool,
    /// Whether each part about to be skipped as latent has its residual evaluated again at its potentials, its
    /// elements as they now stand, every node's, and compared with the one found so when it was marked ready, bit for
    /// bit: an element whose [`crate::Element::stamp_key`] is untrue, or a change the latency's watch did not see,
    /// changes it, and each stamp a large linear part makes from its last one (`component/standing.rs`) is compared with a
    /// whole one. Such a part is counted ([`Network::latency_misses`]) and solved after all. An element whose
    /// [`crate::Element::steady`] is untrue it cannot see (its commit is skipped exactly when its part is, so its
    /// residual does not change): the gates compare every element's committed state with latency and without for that
    /// (`kn-stress`, `gate.rs`; the round 20 review, finding 3). On in debug builds, where the tests run; it costs an
    /// evaluation of every element a skipped part holds.
    pub check: bool,
    /// The radial path: a part whose branches form a forest off the reference (a harness) is solved by eliminating its
    /// trees from their leaves, its linear branches reduced once a step, with the general solver's own Newton iterations
    /// and tolerances (`network/component/radial.rs`). On by default; off, every part takes the general solver, as the
    /// gate that compares the two runs it (`kn-stress`, `gate/radial.rs`).
    pub radial: bool,
    /// The linearly implicit step (physics plan P2, a spike): each part takes one linear solve a step, from the last
    /// committed potentials on the Jacobian there (a W-method's first stage, the Rosenbrock-Euler step; Steihaug &
    /// Wolfbrandt, *Math. Comp.* 33, 1979), with no Newton loop at the solve or the commit. The elements that store
    /// (volumes, cylinder chambers, accumulators, tanks) commit in flux form ([`crate::Element::commit_linear`]): what
    /// they hold moves by the linearised flow the solve balanced at their node, so every node's law holds exactly in
    /// what is stored whatever the linearisation's error, which shows instead as a flow the next step corrects. Off by
    /// default; on, latency and the radial path are not used.
    pub linear: bool,
    /// The secant line (`network/ports.rs`, `secant`): each moved port's line takes the steepest chord to its points at
    /// the last few steps where that is steeper than its own slope (up to twice the steepest own slope among them), so a
    /// kink in its effort (a chamber cavitating, a valve cracking) between two steps' rates is closed in on rather than
    /// stepped across, back and forth, every step. Off by default: it helps the implicit spike (`kn-implicit`), not
    /// today's articulated engine.
    pub secant: bool,
    /// Whether the network fans components, port linearisations and commits across Rayon's pool. On by default; set
    /// `false` for small networks already stepped inside a parallel fleet of islands to avoid nested fork-join overhead.
    pub parallel: bool,
}

impl Default for Settings {
    /// 100 iterations, SPICE's limit for a circuit's operating point (`ITL1`; Nagel, *SPICE2*, UCB/ERL M520, 1975).
    /// A network's first step, and a step after a switching that moves many junctions, is such an operating point
    /// found from far away: each junction comes up a little an iteration under its step limit before Newton's
    /// convergence turns quadratic, and in 27 of 500 random circuits that took 41 to 62 iterations (issue #45). A
    /// step that converges stops at once, so the limit costs only the steps that need it.
    fn default() -> Self {
        Self {
            max_iterations: 100,
            latency: true,
            check: cfg!(debug_assertions),
            radial: true,
            linear: false,
            secant: false,
            parallel: true,
        }
    }
}

/// How a solve went.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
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
    /// Short steps taken by components whose step's equations had no root Newton's method reached from the step's
    /// start (`network::substep`); 0 on an ordinary step.
    pub substeps: u32,
    /// Parts whose matrix could not be factorised in the step's first Newton solve (a pivot of zero, or not
    /// finite): each is stepped short like a part that did not converge, and stays unconverged if that fails.
    pub singular: u32,
    /// Parts whose short steps gave up (a step shorter than the shortest would have been needed): they end the step
    /// unconverged.
    pub gave_up: u32,
}

/// Compact storage for a port's linearisation right-hand side (`(local unknown, dI/drate)`): inline for up to four
/// non-reference terminals (every hydraulic, DC and AC port in Kinetic), heap-backed only for larger custom elements.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) enum PortRhs<S: Scalar> {
    Inline { entries: [(usize, S); 4], len: u8 },
    Heap(Vec<(usize, S)>),
}

impl<S: Scalar> PortRhs<S> {
    pub(crate) fn from_iter(iter: impl Iterator<Item = (usize, S)>) -> Self {
        let mut entries = [(0, S::ZERO); 4];
        let mut len: usize = 0;
        let mut heap: Option<Vec<(usize, S)>> = None;
        for item in iter {
            if let Some(vec) = &mut heap {
                vec.push(item);
            } else if let Some(slot) = entries.get_mut(len) {
                *slot = item;
                len += 1;
            } else {
                let mut vec = Vec::with_capacity(8);
                vec.extend_from_slice(&entries);
                vec.push(item);
                heap = Some(vec);
            }
        }
        match heap {
            Some(vec) => Self::Heap(vec),
            None => Self::Inline { entries, len: u8::try_from(len).unwrap_or(4) },
        }
    }

    pub(crate) fn as_slice(&self) -> &[(usize, S)] {
        match self {
            Self::Inline { entries, len } => entries.get(..usize::from(*len)).unwrap_or(&[]),
            Self::Heap(v) => v.as_slice(),
        }
    }

    pub(crate) fn scale(&mut self, factor: S) {
        match self {
            Self::Inline { entries, len } => {
                for r in entries.get_mut(..usize::from(*len)).unwrap_or(&mut []) {
                    r.1 = r.1 * factor;
                }
            }
            Self::Heap(v) => {
                for r in v {
                    r.1 = r.1 * factor;
                }
            }
        }
    }
}

/// A port's linearisation, found by [`Network::solve`] and used by [`Network::commit`].
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct PortLine<S: Scalar> {
    pub(crate) element: usize,
    /// The element's component (`usize::MAX` for none).
    pub(crate) component: usize,
    /// The port's rate when the step was solved.
    pub(crate) rate: f64,
    /// Its effort at that rate.
    pub(crate) effort: f64,
    /// The fall in effort per unit of rate.
    pub(crate) damping: f64,
    /// The right-hand side of its component's solve per unit of rate (local unknown, value): the change in the
    /// potentials is the solve of the sum over the component's ports of each one's times its change in rate.
    pub(crate) rhs: PortRhs<S>,
}

/// Copies of some of a network's elements, kept to put them back (`network/substep.rs`, `network/finish.rs`).
pub(crate) type Elements<S> = Vec<Box<dyn Element<S>>>;

/// A network of one scalar kind: `f64` for DC, fluids and heat; [`kn_math::Complex`] for AC phasors.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Network<S: Scalar> {
    pub(crate) settings: Settings,
    /// Each node's domain; index 0 is the reference.
    pub(crate) domains: Vec<Domain>,
    /// Its elements. A save writes each one on its own ([`Network::save`]), since only a network built the same way
    /// knows their types to read them back into.
    #[serde(skip)]
    pub(crate) elements: Vec<Box<dyn Element<S>>>,
    /// Each node's potential; `x[0]` is the reference's zero.
    pub(crate) x: Vec<S>,
    /// Which elements' ports have been given a motion ([`Network::set_motion`]); only those are linearised.
    pub(crate) moved: Vec<bool>,
    /// Number of `true` entries in `moved`.
    pub(crate) moved_count: usize,
    /// Elements attached to a [`Store`] as `(element_index, store_index)`, cached when components are built.
    pub(crate) store_elements: Vec<(usize, usize)>,
    /// Reusable per-component right-hand sides and dirty flags for [`Network::correct_for_motion`].
    pub(crate) motion_rhs: Vec<Vec<S>>,
    pub(crate) motion_dirty: Vec<bool>,
    /// The connected components, each with its own factorisation, valid while `built`.
    pub(crate) components: Vec<Component<S>>,
    pub(crate) built: bool,
    /// Each element's component (`usize::MAX` for one whose every terminal is the reference).
    pub(crate) owner: Vec<usize>,
    pub(crate) ctx: Ctx,
    pub(crate) lines: Vec<PortLine<S>>,
    /// Work the ports have taken in, not yet asked after, J ([`Network::take_worked`]).
    worked: f64,
    /// Each part's ports coupled through its nodes over the step just solved (`network/group.rs`).
    pub(crate) groups: Vec<PortGroup>,
    /// The groups of the last step, kept for the next step's skipped parts as `kept_lines` are.
    pub(crate) kept_groups: Vec<PortGroup>,
    /// Whether the solve finds the groups ([`Network::find_port_groups`]).
    pub(crate) grouping: bool,
    /// How far the last commit landed from the groups' line ([`Network::departure`]).
    pub(crate) departure: f64,
    /// Whether the step has been finished ([`Network::finish`]) since its solve, its elements not yet advanced.
    #[serde(skip)]
    pub(crate) finished: bool,
    /// Each component whose finish committed its elements over short steps, with copies of them as they were at the
    /// step's start, for [`Network::rewind`] (`network/finish.rs`).
    #[serde(skip)]
    pub(crate) unwound: Vec<(usize, Elements<S>)>,
    /// With groups found, every node's potential and each port's secant points as they were at the solve's start,
    /// for [`Network::rewind`].
    #[serde(skip)]
    pub(crate) before: (Vec<S>, Vec<ports::Point>),
    pub(crate) report: Report,
    /// The conservation error at the last commit, before the elements' states moved on.
    pub(crate) imbalance: f64,
    /// Whether the last solve was refused (a step that is not a positive, finite length): the commit after it
    /// advances nothing.
    pub(crate) refused: bool,
    /// In the linear step, every node's potential at the solve's start: where the storing elements were linearised.
    pub(crate) x_start: Vec<S>,
    /// What of each port's push is stored over the step, and the potentials it began with (`network/shares.rs`).
    pub(crate) shares: shares::Shares<S>,
    /// Each store's contents and capacity ([`Network::add_store`]).
    pub(crate) stores: Vec<(f64, f64)>,
    /// Elements handed out to change since the last solve, each with its stamp before (`network/latency.rs`), and
    /// each element's flags there.
    pub(crate) touches: Vec<latency::Touch<S>>,
    pub(crate) touched: Vec<u8>,
    /// Each element's `Element::steady`, and the port lines of the last step (`network/latency.rs`).
    pub(crate) steady: Vec<bool>,
    pub(crate) kept_lines: latency::Kept<S>,
    /// Each moved port's point at the last solve, for [`Settings::secant`].
    pub(crate) last_points: Vec<ports::Point>,
    /// Whether `newton_where` is running for a solve rather than a commit's finish.
    pub(crate) in_solve: bool,
    /// Parts the latency check found changed when they were to be skipped ([`Settings::check`]).
    pub(crate) misses: u64,
    /// Elements parked out of the solve and the commit, by index: a reduced interior's, stood in for by its Kron
    /// block's Norton equivalent (`kn-lod-net`).
    #[serde(default)]
    pub(crate) parked: Vec<bool>,
    /// The elements not parked, in order, as the parts were last found; empty where that is all of them, or not known.
    #[serde(skip)]
    pub(crate) awake: Vec<usize>,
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
        // The linear step keeps no latency and takes no radial path: each part is one linear solve a step.
        let settings = if settings.linear { Settings { latency: false, radial: false, ..settings } } else { settings };
        Self {
            settings,
            domains: vec![Domain::Electric],
            elements: Vec::new(),
            x: vec![S::ZERO],
            moved: Vec::new(),
            moved_count: 0,
            store_elements: Vec::new(),
            motion_rhs: Vec::new(),
            motion_dirty: Vec::new(),
            components: Vec::new(),
            built: false,
            owner: Vec::new(),
            ctx: Ctx { dt: Seconds::new(1.0 / 60.0), omega: RadiansPerSecond::ZERO },
            lines: Vec::new(),
            worked: 0.0,
            groups: Vec::new(),
            kept_groups: Vec::new(),
            grouping: false,
            departure: 0.0,
            finished: false,
            unwound: Vec::new(),
            before: (Vec::new(), Vec::new()),
            report: Report::default(),
            imbalance: 0.0,
            refused: false,
            x_start: Vec::new(),
            shares: shares::Shares::new(),
            stores: Vec::new(),
            touches: Vec::new(),
            touched: Vec::new(),
            steady: Vec::new(),
            kept_lines: Vec::new(),
            last_points: Vec::new(),
            in_solve: false,
            misses: 0,
            parked: Vec::new(),
            awake: Vec::new(),
        }
    }

    /// Enables or disables internal Rayon parallelism (set `false` when already stepped inside a parallel island pool).
    pub fn set_parallel(&mut self, parallel: bool) {
        self.settings.parallel = parallel;
    }

    /// A new node.
    pub fn node(&mut self, domain: Domain) -> Node {
        self.domains.push(domain);
        self.x.push(S::ZERO);
        self.built = false;
        Node(self.domains.len() - 1)
    }

    /// Adds an element; its terminals must be nodes of this network.
    pub fn add<T: Element<S>>(&mut self, element: T) -> Handle<T> {
        // A node not yet given a potential starts at its first element's own, if it sets one (`Element::start`).
        if let (Some(v), Some(&t)) = (element.start(), element.terminals().first())
            && let Some(x) = self.x.get_mut(t.index())
            && *x == S::ZERO
        {
            *x = S::real(v);
        }
        self.elements.push(Box::new(element));
        self.built = false;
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
        self.touch(handle.index);
        if let Some(c) = self.owner.get(handle.index).and_then(|&c| self.components.get_mut(c)) {
            c.residual_here = None;
            c.hot = true;
        }
        let e: &mut dyn core::any::Any = self.elements.get_mut(handle.index)?.as_mut();
        e.downcast_mut::<T>()
    }

    /// Has every element carry its liquid `ratio` times as thick as the one it was made for, as cold oil is and hot oil is not. A ratio that is
    /// not finite and positive is ignored.
    pub fn set_viscosity(&mut self, ratio: f64) {
        if !(ratio.is_finite() && ratio > 0.0) {
            return;
        }
        for g in 0..self.elements.len() {
            self.touch(g);
            if let Some(e) = self.elements.get_mut(g) {
                e.set_viscosity(ratio);
            }
        }
        for c in &mut self.components {
            c.residual_here = None;
            c.hot = true;
        }
    }

    /// A store holding `contents` of at most `capacity` (SI units of its domain: m³ for a tank), for elements to share
    /// ([`Element::store`]).
    pub fn add_store(&mut self, contents: f64, capacity: f64) -> Store {
        self.stores.push((contents.clamp(0.0, capacity.max(0.0)), capacity.max(0.0)));
        Store(self.stores.len() - 1)
    }

    /// A store's contents at the last commit.
    #[must_use]
    pub fn store(&self, store: Store) -> f64 {
        self.stores.get(store.0).map_or(0.0, |s| s.0)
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

    /// Writes everything the network carries from one step to the next, every number exactly (see
    /// `kn_physics::World::write_state`): each element's state, as its `Debug` shows it, each node's potential, the
    /// stores, the ports' motion flags and each part's kept linearisation points; with [`Settings::latency`], also
    /// each part's latency bookkeeping, which decides its next skip. So a network with latency and one without write
    /// different states (and a state hash differs) even where every potential, flow and element state is the same bit
    /// for bit (issue #100, `kn-stress`'s `gate::pickup`).
    ///
    /// # Errors
    ///
    /// As `out`'s.
    pub fn write_state(&self, out: &mut impl core::fmt::Write) -> core::fmt::Result {
        for e in &self.elements {
            write!(out, "{e:?}")?;
        }
        for x in &self.x {
            let [re, im] = x.parts();
            write!(out, " {re:?} {im:?}")?;
        }
        write!(out, " {:?} {:?} {:?} {:?}", self.ctx.omega.value(), self.stores, self.moved, self.refused)?;
        // Each part's kept linearisation points, which the next step's first stamp limits from: not a function of the
        // potentials when a commit's Newton finish was skipped (the round 10a review, finding 9).
        for c in &self.components {
            for point in &c.linearised {
                for v in point {
                    let [re, im] = v.parts();
                    write!(out, " {re:?} {im:?}")?;
                }
                write!(out, ";")?;
            }
            // Whether it may be skipped, and what decides that next (`network/latency.rs`).
            if !self.settings.latency {
                continue;
            }
            write!(
                out,
                " {:?} {:?} {} {} {} {} {:?} {}",
                c.latent_ready,
                c.latent_ctx,
                c.calm,
                c.cooldown,
                c.backoff,
                c.last_iterations,
                c.residuals,
                c.stable_points
            )?;
        }
        Ok(())
    }

    /// The connected parts the network is solved in, each on its own (as found at its last solve).
    #[must_use]
    pub fn parts(&self) -> usize {
        self.components.len()
    }

    /// The parts whose last solve was skipped as latent (`network/latency.rs`).
    #[must_use]
    pub fn skipped_parts(&self) -> usize {
        self.components.iter().filter(|c| c.skipped).count()
    }

    /// Whether the general solver accepts the present potentials as the step's answer: at every part, the tests its
    /// Newton iteration stops on (every node's balance within tolerance, and Newton's step from here within the
    /// potentials' tolerance), made at the present potentials without moving them. Call it between [`Network::solve`]
    /// and [`Network::commit`]: a gate's check that another path's answer (the radial path's, [`Settings::radial`]) is
    /// one the general solver could have stopped at.
    pub fn general_accepts(&mut self) -> bool {
        let around = Around::plain(&self.elements, &self.ctx, self.settings.max_iterations);
        let x = &self.x;
        self.components.iter_mut().all(|c| {
            c.gather(x);
            c.accepts(around)
        })
    }

    /// The solves the radial path made, and those it handed to the general solver, since the network was made (or its
    /// topology last changed): how much of the network the radial path carries ([`Settings::radial`]).
    #[must_use]
    pub fn radial_solves(&self) -> (u64, u64) {
        self.components.iter().fold((0, 0), |(s, f), c| (s + c.radial_solves, f + c.radial_fallbacks))
    }

    /// Parts the latency check found changed when they were to be skipped, since the network was made: zero unless
    /// an element's [`crate::Element::stamp_key`] is untrue or a change goes unwatched ([`Settings::check`]).
    #[must_use]
    pub fn latency_misses(&self) -> u64 {
        self.misses + self.components.iter().map(|c| c.misses).sum::<u64>()
    }

    /// Element `index`'s flows out of its terminals at the present potentials, by its own law, into `out` (empty if
    /// there is no such element): what it carries, for comparing two solves of one network.
    pub fn element_flows(&self, index: usize, out: &mut Vec<S>) {
        out.clear();
        let Some(e) = self.elements.get(index) else { return };
        let t = e.terminals();
        let v: Vec<S> = t.iter().map(|k| self.x.get(k.index()).copied().unwrap_or(S::ZERO)).collect();
        out.resize(t.len(), S::ZERO);
        let mut jac = vec![S::ZERO; t.len() * t.len()];
        e.eval(&self.ctx, &v, out, &mut jac);
    }

    /// Element `index`'s flows into it from its terminals and their Jacobian (`jac[i · n + j]`, `n` terminals), at the
    /// present potentials and the last step's context: its linearisation there (empty if there is no such element).
    pub fn element_linearisation(&self, index: usize, flows: &mut Vec<S>, jac: &mut Vec<S>) {
        flows.clear();
        jac.clear();
        let Some(e) = self.elements.get(index) else { return };
        let t = e.terminals();
        let v: Vec<S> = t.iter().map(|k| self.x.get(k.index()).copied().unwrap_or(S::ZERO)).collect();
        flows.resize(t.len(), S::ZERO);
        jac.resize(t.len() * t.len(), S::ZERO);
        e.eval(&self.ctx, &v, flows, jac);
    }

    /// Parks element `index` out of the solve and the commit, or brings it back: a reduced interior's elements, while
    /// a Kron block's equivalent stands in for them (`docs/design/lod-networks.md` §7.2). The parts are found again
    /// at the next solve.
    pub fn park(&mut self, index: usize, parked: bool) {
        if index >= self.elements.len() {
            return;
        }
        self.parked.resize(self.elements.len(), false);
        if let Some(p) = self.parked.get_mut(index) {
            if *p != parked {
                self.built = false;
            }
            *p = parked;
        }
    }

    /// Whether element `index` is parked.
    #[must_use]
    pub fn is_parked(&self, index: usize) -> bool {
        self.parked.get(index).copied().unwrap_or(false)
    }

    /// Sets a node's potential, as a reduced interior's restored values are put back before its elements return to
    /// the solve; the parts are found again at the next solve, so no part keeps a solve made before it.
    pub fn set_potential(&mut self, node: Node, value: S) {
        if node.index() != 0
            && let Some(x) = self.x.get_mut(node.index())
        {
            *x = value;
            self.built = false;
        }
    }

    /// Element `index`'s terminals (empty if there is no such element).
    #[must_use]
    pub fn terminals(&self, index: usize) -> &[Node] {
        self.elements.get(index).map_or(&[], |e| e.terminals())
    }

    /// Element `index`'s committed state, as its `Debug` shows it (empty if there is no such element): its readouts
    /// and stored state, for comparing two runs of one network (the round 20 review, findings 2 and 3: the latency
    /// gates compared flows by each element's law, which a stale readout does not change).
    pub fn element_state(&self, index: usize, out: &mut String) {
        use core::fmt::Write as _;
        out.clear();
        if let Some(e) = self.elements.get(index) {
            let _ = write!(out, "{e:?}");
        }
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
    /// and each port's effort and its linearisation in the port's rate (see [`Network::drive`]). A part whose matrix
    /// cannot be factorised is reported in [`Report::singular`] and leaves the step unconverged; the others solve.
    ///
    /// # Errors
    ///
    /// [`SolveError::InvalidInput`] for a step that is
    /// not a positive, finite length, which changes nothing (and the commit after it advances nothing: every
    /// element's state divides by the step, and one of zero made a cylinder's oil NaN for good).
    pub fn solve(&mut self, dt: Seconds) -> Result<Report, SolveError> {
        self.refused = !(dt.value() > 0.0 && dt.value().is_finite());
        if self.refused {
            self.lines.clear();
            return Err(SolveError::InvalidInput);
        }
        self.ctx.dt = dt;
        self.finished = false;
        self.unwound.clear();
        if self.grouping {
            self.before.0.clone_from(&self.x);
            self.before.1.clone_from(&self.last_points);
        }
        if self.settings.linear {
            self.x_start.clone_from(&self.x);
            for c in &mut self.components {
                c.newton = false;
            }
        }
        self.begin_shares();
        let mut report = kn_math::profile::phase("net: solve's newton", || self.newton())?;
        self.mark_ready();
        if !report.converged {
            self.substep_unconverged(false, &mut report);
        }
        kn_math::profile::phase("net: find_shares", || self.find_shares());
        kn_math::profile::phase("net: linearise_ports", || self.linearise_ports());
        kn_math::profile::phase("net: group_ports", || self.group_ports());
        self.report = report;
        Ok(report)
    }

    /// Finishes the step: the potentials are moved to each port's motion now set (the mean over the step, from
    /// the multibody solver) along the step's linearisation, Newton's method finishes them where the network is
    /// nonlinear ([`Network::finish`], unless it has run since the solve), and every element's state advances. Couple
    /// at 1/240 s or finer: at 1/60 s a stiff hydraulic circuit's finished commit drifted from the line the multibody
    /// solver used and rang (`docs/decisions.md`, entry 4).
    pub fn commit(&mut self) {
        if !core::mem::take(&mut self.finished) {
            self.finish();
        }
        self.finished = false;
        self.unwound.clear();
        if core::mem::take(&mut self.refused) {
            return;
        }
        // Each element's state advances from its own terminals alone, so they advance side by side; a component
        // that took short steps commits over its last one (`latency.rs`).
        kn_math::profile::phase("net: element commits", || self.commit_elements(COMMITS_PER_TASK));
        self.work_ports();
        self.keep_lines();
        self.end_shares();
        kn_math::profile::phase("net: move_stores", || self.move_stores());
        if !self.settings.linear && kn_math::profile::ENABLED {
            self.profile_counts();
        }
    }

    /// Each store's contents moved on by its elements' moves, summed in their order, kept within its capacity, and
    /// handed back to them. A store's contents are read by its elements' stamps (a tank fitting's head), so a part
    /// with an element on a store whose contents changed is not latent (`network/latency.rs`; the round 20 review,
    /// finding 1: a quiet part kept the old head while another part drew the tank down, and made oil from nothing).
    fn move_stores(&mut self) {
        if self.stores.is_empty() || self.store_elements.is_empty() {
            return;
        }
        let before: Vec<u64> = self.stores.iter().map(|s| s.0.to_bits()).collect();
        for &(g, s) in &self.store_elements {
            if let (Some(e), Some(store)) = (self.elements.get_mut(g), self.stores.get_mut(s)) {
                store.0 += e.take_stored();
            }
        }
        for store in &mut self.stores {
            store.0 = store.0.clamp(0.0, store.1);
        }
        let latency = self.settings.latency;
        for &(g, s) in &self.store_elements {
            if let (Some(e), Some(&(contents, _))) = (self.elements.get_mut(g), self.stores.get(s)) {
                e.set_store(contents);
                if latency
                    && before.get(s) != Some(&contents.to_bits())
                    && let Some(c) = self.owner.get(g).and_then(|&c| self.components.get_mut(c))
                {
                    c.unready();
                }
            }
        }
    }

    /// Hands each component's work since the last commit to the profile, by the component's size.
    fn profile_counts(&mut self) {
        for c in &mut self.components {
            let k = core::mem::take(&mut c.counts);
            if k.solves == 0 {
                continue;
            }
            let n = c.nodes.len();
            for (what, v) in [
                ("solves", k.solves),
                ("newton iterations", k.iterations),
                ("element passes", k.stamps),
                ("factorisations", k.factorisations),
                ("line-search trials", k.trials),
                ("short steps", k.substeps),
            ] {
                kn_math::profile::count(&format!("net {n:>6} unknowns: {what}"), v);
            }
        }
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
    /// committed potentials, as a multiple of the node's domain tolerance: at most 1 when converged.
    #[must_use]
    pub fn imbalance(&self) -> f64 {
        self.imbalance
    }
}
