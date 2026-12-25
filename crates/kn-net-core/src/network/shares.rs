//! What a port's line pushes its joint with over a step, where what it moves is stored (`docs/decisions.md` §1516).
//!
//! The push that keeps a mass on a spring swinging as long as it should is the spring's mean over the time its rate
//! goes from one step's to the next's. The step's END's, which each solve finds, comes late, and lateness is damping: `¼ ω h`
//! of critical where the rates stand at the steps' ends (`x₁ = x₀ + ½ h (v₀ + v₁)`: the articulated solver's free motion),
//! and `½ ω h` where they stand half-way between ([`PortRates::Between`]: the machine solver). A chamber with its valves shut
//! is such a spring. What a port drives through a resistance (a motor against its own winding, a pump against a relief) is a damper,
//! and there the end's push is the one that stays stable however stiff (§4).
//!
//! **Which of the two a node is over the step is a number.** Flow pushed into it raises the part's potentials by
//! `Δ = G⁻¹ e`; of the power that takes, `e · Δ = Z`, the part `Σ_k s_k Δ_k²` goes into what the elements store (`s_k`
//! each one's slope of what it holds over the step's length, [`Element::stores`]) and the rest into what lies between
//! them. The first over the whole is the node's share `σ`: one where all is shut in, `1 / (1 + h / τ)` in a chamber
//! that empties in the time `τ`, nothing where nothing stores. The push is `σ` of the start's and the rest of the
//! end's, right to second order.
//!
//! **Oil that tears apart within the step** pushed for a sliver of it: stiff at the start, it holds a thousand times more a pascal
//! once it is hollow. The mean of a push over a way out is `∫ p dV / ∫ dV`, and `dV = s dp`: by the slopes at the two ends, the start's weight is
//! `s₀ / (s₀ + s₁)` and not a half. So a store counts in `σ` by `2 s₀ s₁ / (s₀ + s₁)` where its slope grows. With the whole
//! of the start's push a 3.5 kg load was thrown off its burst chamber with a million times what the oil had held.
//!
//! **The start's push falls with the rate too**, by the whole impedance `Z` as the end's does, but measured from each
//! rate's own running mean `u` (`u₀ = ½ (u₋₁ + v₀)`) and not from nought: `p₀ − Z J (v₁ − u₀)`. A slow swing hardly sees
//! it, and what changes from one step to the next, a light rod on a stiff chamber or oil let go at the edge of a vacuum,
//! is held by it. On shut oil a swing at 240 steps a second loses 0.05 % of critical at 4 Hz, 0.4 % at 8 and 2 % at 16 with its rates at the steps'
//! ends, where the end's push took 2.6, 5 and 10, and twice all of these with its rates between; in random parts of up to five chambers and four masses, at any
//! stiffness, nothing grows (§1516).
//!
//! **How much of the start's** goes by where the joint's solver keeps its rates ([`PortRates`]). Between the steps, the start is
//! the middle, and all of `σ` is the start's. At their ends the middle is half the start's and half the end's. A joint moved in `n`
//! parts of the step, by the rate each ends with, is in between: `½ (1 + 1 / n)`.

use rayon::prelude::*;

use super::Network;
use super::component::Component;
use crate::Scalar;
use crate::element::{Ctx, Element, Handle};
use kn_sparse::Squares;

/// Where the solver that steps a port's joint keeps its rate, by how it moves the joint from its place `x₀` to `x₁` over a
/// step `h` with the rate going from `v₀` to `v₁`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum PortRates {
    /// At the steps' ends: `x₁ = x₀ + ½ h (v₀ + v₁)`, however many substeps it takes, as a push is held over all of them
    /// (`kn-physics`, by its joints' free motion).
    AtEnds,
    /// Half-way between, each of so many like parts of the step moved by the rate it ends with: `x₁ = x₀ + h v₁` in one part (the
    /// machine solver, and whoever steps a rod so by hand), and nearer to the ends' mean the more there are.
    Between(usize),
}

impl PortRates {
    /// How much of a stored push the step's middle has from its start: all where the rates stand half-way between the steps, half
    /// where they stand at the ends.
    fn held(self) -> f64 {
        match self {
            Self::AtEnds => 0.5,
            Self::Between(parts) => 0.5 + 0.5 / f64::from(u32::try_from(parts.max(1)).unwrap_or(u32::MAX)),
        }
    }
}

/// Up to this many parts are found in turn: a crane's one part of sixty nodes takes some twenty microseconds, less than
/// waking other threads for a few such.
pub(super) const PARTS_IN_TURN: usize = 4;

/// A port's rate within this of its running mean (m/s or rad/s, and as a share of the rate) is at it.
const SAME: f64 = 1e-9;

/// What the ports push with over the step just solved, where it is stored.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct Shares<S> {
    /// How much of a stored push is the step's start's, by the port's element; nothing until a caller tells where its rate stands
    /// ([`Network::set_rates`]), and its push is then the step's end's.
    held: Vec<f64>,
    /// The potentials at the step's start, and how many nodes of them a step has found: a node new since has none.
    from: Vec<S>,
    known: usize,
    /// Each moved port's rate's running mean, by its element, and whether this step's rates are in them: a step taken
    /// again begins with the same.
    means: Vec<Option<f64>>,
    taken: bool,
    /// Each part's own; empty until found again for new parts.
    #[serde(skip)]
    kept: Vec<Kept<S>>,
    /// The potential each stored node a port moves pushes with, by the network's nodes in order.
    pushes: Vec<(usize, S)>,
}

impl<S: Scalar> Shares<S> {
    /// None yet.
    pub(super) const fn new() -> Self {
        Self {
            held: Vec::new(),
            from: Vec::new(),
            known: 0,
            means: Vec::new(),
            taken: false,
            kept: Vec::new(),
            pushes: Vec::new(),
        }
    }

    /// What node `n` pushes with over the step, if it is not the step's end's potential.
    pub(super) fn push(&self, n: usize) -> Option<S> {
        let k = self.pushes.binary_search_by_key(&n, |p| p.0).ok()?;
        self.pushes.get(k).map(|p| p.1)
    }
}

impl<S: Scalar> Network<S> {
    /// Tells the network where the solver that steps the joint of port `h` keeps its rate: the port then pushes with the mean
    /// of what is stored where it pushes over the step rather than with its end's, so that a mass on shut oil or air swings as long
    /// as it should (`network/shares.rs`). Until told, its push is the step's end's, which is right for a joint held or driven. Where
    /// ports of one part differ, the part goes by the one with the least of the start's.
    pub fn set_rates<T: Element<S>>(&mut self, h: Handle<T>, rates: PortRates) {
        let at = h.index();
        if self.shares.held.len() <= at {
            self.shares.held.resize(at + 1, 0.0);
        }
        if let Some(held) = self.shares.held.get_mut(at) {
            *held = rates.held();
        }
    }

    /// The network's parts were made again.
    pub(super) fn new_parts(&mut self) {
        self.shares.kept.clear();
    }

    /// Before a solve: the potentials it starts from, and each port's rate taken into its running mean.
    pub(super) fn begin_shares(&mut self) {
        self.shares.pushes.clear();
        if self.shares.held.is_empty() {
            return;
        }
        let known = self.x.get(..self.shares.known).unwrap_or(&self.x);
        self.shares.from.clear();
        self.shares.from.extend_from_slice(known);
        if core::mem::replace(&mut self.shares.taken, true) {
            return;
        }
        self.shares.means.resize(self.elements.len(), None);
        let ports = self.shares.means.iter_mut().zip(&self.elements).zip(&self.moved).zip(&self.owner);
        for (((mean, e), _), &part) in ports.filter(|((_, moved), _)| **moved) {
            let rate = e.motion().0;
            let was = mean.unwrap_or(rate);
            let now =
                if (rate - was).abs() <= SAME * kn_math::det::max(rate.abs(), 1.0) { rate } else { 0.5 * (was + rate) };
            *mean = Some(now);
            // Its line is another until its mean has come up with it, however still its part's potentials stand.
            if now.to_bits() != was.to_bits()
                && let Some(c) = self.components.get_mut(part)
            {
                c.unready();
            }
        }
    }

    /// After a commit: every node's potential is one a step ended with, and the next solve is a new step's.
    pub(super) fn end_shares(&mut self) {
        self.shares.known = self.x.len();
        self.shares.taken = false;
    }

    /// After a solve: what every stored node a port moves pushes with, part by part side by side.
    pub(super) fn find_shares(&mut self) {
        if self.shares.held.is_empty() {
            return;
        }
        if self.shares.kept.len() != self.components.len() {
            let stores = |c: &Component<S>, k: usize| element(c, k, &self.elements).is_some_and(|e| e.stores());
            let storing = |c: &Component<S>| (0..c.elements.len()).filter(|&k| stores(c, k)).collect();
            self.shares.kept =
                self.components.iter().map(|c| Kept { storing: storing(c), ..Kept::default() }).collect();
        }
        let moves = self.moves();
        let mut kept = core::mem::take(&mut self.shares.kept);
        let around = Around { elements: &self.elements, ctx: &self.ctx, shares: &self.shares };
        // The parts moved, each with its own ports' moves.
        let mut parts: Vec<Moved<'_, S>> = Vec::new();
        let mut left = moves.as_slice();
        for (part, (c, kept)) in self.components.iter().zip(&mut kept).enumerate() {
            let (own, rest) = left.split_at(left.partition_point(|m| m.part <= part));
            left = rest;
            if !own.is_empty() {
                parts.push((c, own, kept));
            }
        }
        let find = |(c, own, kept): &mut Moved<'_, S>| around.pushes(c, own, kept);
        if self.settings.parallel && parts.len() > PARTS_IN_TURN {
            parts.par_iter_mut().for_each(find);
        } else {
            parts.iter_mut().for_each(find);
        }
        let mut pushes = core::mem::take(&mut self.shares.pushes);
        pushes.clear();
        pushes.extend(parts.iter().flat_map(|(.., kept)| &kept.pushes));
        pushes.sort_unstable_by_key(|p| p.0);
        self.shares.pushes = pushes;
        self.shares.kept = kept;
    }

    /// What each port of a part that stores draws from its nodes for its rate's lead over its running mean, by part.
    fn moves(&mut self) -> Vec<Move<S>> {
        let mut out = Vec::new();
        let mut read = Read::default();
        for (g, e) in self.elements.iter_mut().enumerate() {
            let Some(mean) = self.shares.means.get(g).copied().flatten() else { continue };
            let Some(part) = self.owner.get(g).copied() else { continue };
            let Some(c) = self.components.get(part).filter(|c| c.ports && !c.skipped) else { continue };
            if self.shares.kept.get(part).is_none_or(|k| k.storing.is_empty()) {
                continue;
            }
            let Some(terms) = c.elements.binary_search(&g).ok().and_then(|k| c.terms.get(k)) else { continue };
            let held = self.shares.held.get(g).copied().unwrap_or(0.0);
            let first = out.len();
            out.extend(terms.iter().map(|&slot| Move { part, slot, flow: S::ZERO, held }));
            let (rate, position) = e.motion();
            if rate.to_bits() == mean.to_bits() {
                continue;
            }
            // Its flows' own slope with its rate, by the nudge its line is found with (`ports.rs`).
            let delta = 1e-3 * kn_math::det::max(rate.abs(), 1.0);
            let lead = S::real((rate - mean) / delta);
            read.at(e.as_ref(), &self.ctx, c, terms);
            for (m, &flow) in out.iter_mut().skip(first).zip(&read.flows) {
                m.flow = flow * lead;
            }
            e.set_motion(rate + delta, position);
            read.at(e.as_ref(), &self.ctx, c, terms);
            e.set_motion(rate, position);
            for (m, &flow) in out.iter_mut().skip(first).zip(&read.flows) {
                m.flow -= flow * lead;
            }
        }
        out.retain(|m| m.slot > 0);
        out.sort_by_key(|m| m.part);
        out
    }
}

/// Part `c`'s `k`th element, of the network's `all`.
fn element<'a, S: Scalar>(c: &Component<S>, k: usize, all: &'a [Box<dyn Element<S>>]) -> Option<&'a dyn Element<S>> {
    c.elements.get(k).and_then(|&g| all.get(g)).map(AsRef::as_ref)
}

/// What a port gives one of its part's nodes for its rate's lead over its running mean.
#[derive(Clone, Copy)]
struct Move<S> {
    part: usize,
    /// The part's own node (not the reference).
    slot: usize,
    flow: S,
    /// How much of a stored push is the start's by the port's rates.
    held: f64,
}

/// A part that ports move, what they give it, and its own.
type Moved<'a, S> = (&'a Component<S>, &'a [Move<S>], &'a mut Kept<S>);

/// What a part's shares are found from.
struct Around<'a, S: Scalar> {
    elements: &'a [Box<dyn Element<S>>],
    ctx: &'a Ctx,
    shares: &'a Shares<S>,
}

/// An element's terminal potentials, its flows at them and their Jacobian.
#[derive(Default)]
struct Read<S> {
    v: Vec<S>,
    flows: Vec<S>,
    jac: Vec<S>,
}

impl<S: Scalar> Read<S> {
    /// Element `e`'s, its terminals at part `c`'s local nodes `terms`.
    fn at(&mut self, e: &dyn Element<S>, ctx: &Ctx, c: &Component<S>, terms: &[usize]) {
        let n = terms.len();
        self.v.clear();
        self.v.extend(terms.iter().map(|&t| c.x.get(t).copied().unwrap_or(S::ZERO)));
        self.flows.clear();
        self.flows.resize(n, S::ZERO);
        self.jac.clear();
        self.jac.resize(n * n, S::ZERO);
        e.eval(ctx, &self.v, &mut self.flows, &mut self.jac);
    }
}

/// What finding a part's shares keeps from one step to the next: the part's elements that store, by their places in it, and scratch.
#[derive(Clone, Debug, Default)]
struct Kept<S> {
    storing: Vec<usize>,
    /// The unknowns its ports move, and by how much for their rates' leads.
    at: Vec<usize>,
    rises: Vec<(usize, S)>,
    y: Vec<S>,
    rows: Vec<usize>,
    /// The slopes at the step's start and end.
    slopes: (Vec<f64>, Vec<f64>),
    squares: Squares<S>,
    found: Vec<(S, S)>,
    /// What each of `at` pushes with, by the network's node.
    pushes: Vec<(usize, S)>,
}

impl<S: Scalar> Around<'_, S> {
    /// The nodes of part `c` that its ports move (`moves`), by the network's nodes, each with what it pushes with, into `kept`.
    fn pushes(&self, c: &Component<S>, moves: &[Move<S>], kept: &mut Kept<S>) {
        let Kept { storing, at, rises, y, rows, slopes, squares, found, pushes } = kept;
        pushes.clear();
        let held = moves.iter().fold(1.0, |least: f64, m| kn_math::det::min(least, m.held));
        if held <= 0.0 {
            return;
        }
        at.clear();
        at.extend(moves.iter().filter_map(|m| m.slot.checked_sub(1)));
        at.sort_unstable();
        at.dedup();
        rises.clear();
        rises.extend(at.iter().map(|&k| (k, S::ZERO)));
        for m in moves {
            let place = m.slot.checked_sub(1).and_then(|k| at.binary_search(&k).ok());
            if let Some((_, r)) = place.and_then(|k| rises.get_mut(k)) {
                *r += m.flow;
            }
        }
        c.lu.solve_at(rises, y, rows);
        self.slopes(c, storing, (&mut slopes.0, &mut slopes.1));
        c.lu.squares_at(&slopes.1, at, squares, found);
        for ((&k, &(whole, stored)), &(_, rise)) in at.iter().zip(found.iter()).zip(rises.iter()) {
            let ([whole, _], [stored, _]) = (whole.parts(), stored.parts());
            let share = stored / whole;
            let end = c.x.get(k + 1).copied().unwrap_or(S::ZERO);
            let node = c.nodes.get(k).and_then(|&n| Some((n, *self.shares.from.get(n)?)));
            if let Some((n, from)) = node.filter(|_| whole > 0.0 && share.is_finite()) {
                let start = from + rise;
                let share = held * kn_math::det::clamp(share, 0.0, 1.0);
                pushes.push((n, end + (start - end) * S::real(share)));
            }
        }
    }

    /// The slope of what the elements of part `c` that store (`storing`) hold at each of its unknowns over the step's length, as far as
    /// the step's start has it too: `2 s₀ s₁ / (s₀ + s₁)` where it was `s₀` there and is more, `s₁`, at the end.
    fn slopes(&self, c: &Component<S>, storing: &[usize], (starts, ends): (&mut Vec<f64>, &mut Vec<f64>)) {
        for s in [&mut *starts, &mut *ends] {
            s.clear();
            s.resize(c.nodes.len(), 0.0);
        }
        let from = |t: usize| self.shares.from.get(*c.nodes.get(t.checked_sub(1)?)?).copied();
        let end = |t: usize| c.x.get(t).copied();
        for &k in storing {
            let (Some(e), Some(terms)) = (element(c, k, self.elements), c.terms.get(k)) else { continue };
            let stored = Stored { e, ctx: self.ctx, terms };
            stored.slopes(from, starts);
            stored.slopes(end, ends);
        }
        for (end, &start) in ends.iter_mut().zip(starts.iter()) {
            if start < *end {
                *end = 2.0 * start * *end / (start + *end);
            }
        }
    }
}

/// An element that stores, its terminals at a part's local nodes `terms`, and what the step it is asked over is.
struct Stored<'a, S: Scalar> {
    e: &'a dyn Element<S>,
    ctx: &'a Ctx,
    terms: &'a [usize],
}

impl<S: Scalar> Stored<'_, S> {
    /// Adds the slope of each terminal's flow with its own potential, where it is above nothing, to its unknown's in `slopes`, at the
    /// potentials that `x` gives the nodes.
    fn slopes(&self, x: impl Fn(usize) -> Option<S>, slopes: &mut [f64]) {
        match self.terms.len() {
            1 => self.few::<1, 1>(x, slopes),
            2 => self.few::<2, 4>(x, slopes),
            3 => self.few::<3, 9>(x, slopes),
            4 => self.few::<4, 16>(x, slopes),
            n => {
                let v: Vec<S> = self.terms.iter().map(|&t| x(t).unwrap_or(S::ZERO)).collect();
                let (mut flows, mut jac) = (vec![S::ZERO; n], vec![S::ZERO; n * n]);
                self.e.eval(self.ctx, &v, &mut flows, &mut jac);
                self.add(&jac, slopes);
            }
        }
    }

    /// [`Self::slopes`] of an element of `N` terminals (`NN` = `N²`), on the stack.
    fn few<const N: usize, const NN: usize>(&self, x: impl Fn(usize) -> Option<S>, slopes: &mut [f64]) {
        let mut v = [S::ZERO; N];
        for (v, &t) in v.iter_mut().zip(self.terms) {
            *v = x(t).unwrap_or(S::ZERO);
        }
        let mut jac = [S::ZERO; NN];
        self.e.eval(self.ctx, &v, &mut [S::ZERO; N], &mut jac);
        self.add(&jac, slopes);
    }

    /// Adds the diagonal of `jac`, where it is above nothing.
    fn add(&self, jac: &[S], slopes: &mut [f64]) {
        let own = jac.iter().step_by(self.terms.len() + 1);
        for (slot, slope) in self.terms.iter().zip(own).filter_map(|(t, s)| Some((t.checked_sub(1)?, s.parts()[0]))) {
            if let Some(s) = slopes.get_mut(slot).filter(|_| slope > 0.0) {
                *s += slope;
            }
        }
    }
}
