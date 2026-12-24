//! Exact latency. A part of the network whose inputs have not changed since a solve that left it where it was is
//! not solved again, and its steady elements are not committed again: a quiet grid's step costs its protection's
//! commits and little else.
//!
//! This is the latency of event-driven circuit simulation (Rabbat, Sangiovanni-Vincentelli & Hsieh, "A latent
//! macromodular approach to large-scale sparse networks", *IEEE Trans. Circuits Syst.* 23(12), 1976; Newton &
//! Sangiovanni-Vincentelli, "Relaxation-based electrical simulation", *IEEE Trans. CAD* 3(4), 1984) at a tolerance of
//! zero: a part is latent only when every number its solve reads is the same, bit for bit, as at a solve that moved
//! nothing.
//!
//! What a part's solve reads: its potentials, its elements' stamps (each a function of the element's own state, the
//! step and the frequency, `Element::eval` taking `&self`; an element's state includes its store's contents), and for a nonlinear part the points its junctions were last
//! limited from. So a part is latent when all of these hold:
//!
//! - its last solve converged in its first Newton iteration and left its junctions' points as they were (a nonlinear
//!   part: the step it found was within tolerance and was not taken, so a repeat from the same inputs is the same
//!   computation, bit for bit), or it is linear (its solve is one stamp, one factorisation and one refinement step: a
//!   repeat moves its potentials by that step's rounding alone);
//! - the commit after it did not move its potentials (no port's rate moved, no Newton finish), and every element whose
//!   commit may change its stamp (`Element::steady` false: a breaker's trip, a battery's charge) gave the same stamp
//!   after its commit as before it;
//! - every element handed out to change since (`Network::get_mut`, `Network::set_motion`) gives the same stamp as it
//!   did before it was handed out;
//! - the step and the frequency are the same;
//! - no store one of its elements draws on changed at the last commit (a tank fitting's head: `Network::move_stores`).
//!
//! "The same stamp" is the element's [`crate::Element::stamp_key`] when it gives one (a breaker: whether it is closed),
//! else its flows and Jacobian at the present potentials, bit for bit.
//!
//! A part whose commit changed a stamp is not tracked for a while (doubling, to 64 steps), so a harness whose every
//! battery discharges each step does not pay two evaluations an element for nothing.

use core::sync::atomic::{AtomicBool, Ordering};

use rayon::prelude::*;

use super::component::Around;
use super::{Network, PortLine};
use crate::Scalar;
use crate::element::{Ctx, Element};

/// An element's stamp as kept for comparison: its key, or its flows and Jacobian.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Stamp<S: Scalar> {
    key: Option<u64>,
    flows: Vec<S>,
    jac: Vec<S>,
}

/// What a commit reads of a part ([`Network::commit_elements`]).
#[derive(Clone, Copy, Debug, Default)]
struct PartCommit {
    skipped: bool,
    track: bool,
    newton: bool,
    dt: Option<f64>,
}

/// An element handed out to change, and its stamp before.
#[derive(serde::Serialize, serde::Deserialize)]
pub(crate) struct Touch<S: Scalar> {
    element: usize,
    before: Stamp<S>,
}

/// Bits of `Network::touched`: an element's stamp is kept for the next solve's comparison; it was handed out since
/// its last commit.
const SNAPPED: u8 = 1;
const DIRTY: u8 = 2;

/// Solves in a row a linear part's refinement must have stagnated before it rests (the AC-grid spike's choice; with it
/// the circuit fuzz's worst element current differed from an every-step solve's by 1.5e-11 A).
const REFINE: u32 = 2;

/// The most elements awake, where others are parked, that commit one after another: a town of 26,000 cables has some
/// 1,500 awake, and going over all of them side by side to find those cost more than their commits.
const IN_TURN: usize = 2048;

/// The longest a part goes untracked after a commit changed its stamp, steps.
const LONGEST_COOLDOWN: u32 = 64;

/// An element's stamp at the network's potentials `x`, into `out` (`v` scratch).
fn stamp_of<S: Scalar>(e: &dyn Element<S>, ctx: &Ctx, x: &[S], v: &mut Vec<S>, out: &mut Stamp<S>) {
    out.key = e.stamp_key();
    if out.key.is_some() {
        return;
    }
    let t = e.terminals();
    let n = t.len();
    v.clear();
    v.extend(t.iter().map(|k| x.get(k.index()).copied().unwrap_or(S::ZERO)));
    out.flows.clear();
    out.flows.resize(n, S::ZERO);
    out.jac.clear();
    out.jac.resize(n * n, S::ZERO);
    e.eval(ctx, v, &mut out.flows, &mut out.jac);
}

/// Gathers terminal potentials `terms` from `x` into stack buffer `stack` (falling back to heap `vec` above 8 terms).
#[inline]
fn gather_terms<'a, S: Scalar>(terms: &[crate::Node], x: &[S], stack: &'a mut [S; 8], vec: &'a mut Vec<S>) -> &'a [S] {
    let at = |n: &crate::Node| x.get(n.index()).copied().unwrap_or(S::ZERO);
    // Nearly every element has two or three.
    if let [a, b] = terms {
        [stack[0], stack[1]] = [at(a), at(b)];
        &stack[..2]
    } else if let [a, b, c] = terms {
        [stack[0], stack[1], stack[2]] = [at(a), at(b), at(c)];
        &stack[..3]
    } else if let Some(dst) = stack.get_mut(..terms.len()) {
        for (slot, n) in dst.iter_mut().zip(terms) {
            *slot = x.get(n.index()).copied().unwrap_or(S::ZERO);
        }
        dst
    } else {
        vec.clear();
        vec.extend(terms.iter().map(|n| x.get(n.index()).copied().unwrap_or(S::ZERO)));
        vec.as_slice()
    }
}

/// Bit-for-bit equality of two slices of numbers.
fn same_bits<S: Scalar>(a: &[S], b: &[S]) -> bool {
    a.len() == b.len()
        && a.iter().zip(b).all(|(x, y)| {
            let (p, q) = (x.parts(), y.parts());
            p.iter().zip(&q).all(|(u, w)| u.to_bits() == w.to_bits())
        })
}

fn same<S: Scalar>(a: &Stamp<S>, b: &Stamp<S>) -> bool {
    a.key == b.key && same_bits(&a.flows, &b.flows) && same_bits(&a.jac, &b.jac)
}

impl<S: Scalar> Network<S> {
    /// Each element's `steady` flag, kept once a topology so the commit need not reach every element to ask.
    pub(super) fn note_steady(&mut self) {
        if self.settings.latency {
            self.steady = self.elements.iter().map(|e| e.steady()).collect();
            self.touched.clear();
            self.touched.resize(self.elements.len(), 0);
        }
    }

    /// Before element `g` is handed out to change: its stamp at the present potentials, kept once a step for the next
    /// solve to compare, if its part could be latent.
    pub(super) fn touch(&mut self, g: usize) {
        if !self.settings.latency {
            return;
        }
        if self.touched.len() < self.elements.len() {
            self.touched.resize(self.elements.len(), 0);
        }
        let Some(flag) = self.touched.get_mut(g) else { return };
        *flag |= DIRTY;
        if *flag & SNAPPED != 0 {
            return;
        }
        if !self.built {
            return;
        }
        *flag |= SNAPPED;
        let Some(e) = self.elements.get(g) else { return };
        let mut before = Stamp::default();
        stamp_of(e.as_ref(), &self.ctx, &self.x, &mut Vec::new(), &mut before);
        self.touches.push(Touch { element: g, before });
    }

    /// At a solve: each element handed out since the last is stamped again where it was kept; a part one of whose
    /// stamps changed is solved.
    pub(super) fn compare_touches(&mut self) {
        let touches = core::mem::take(&mut self.touches);
        let (mut v, mut now) = (Vec::new(), Stamp::default());
        for t in &touches {
            if let Some(flag) = self.touched.get_mut(t.element) {
                *flag &= !SNAPPED;
            }
            let Some(&c) = self.owner.get(t.element) else { continue };
            let Some(e) = self.elements.get(t.element) else { continue };
            stamp_of(e.as_ref(), &self.ctx, &self.x, &mut v, &mut now);
            if !same(&now, &t.before)
                && let Some(part) = self.components.get_mut(c)
            {
                part.unready();
                part.handed.push(t.element);
            }
        }
        self.touches = touches;
        self.touches.clear();
    }

    /// Before a solve: which parts are skipped this step.
    pub(super) fn choose_skipped(&mut self) {
        let (latency, ctx, check) = (self.settings.latency, self.ctx, self.settings.check);
        let around = Around::new(&self.elements, &self.ctx, &self.settings);
        for c in &mut self.components {
            c.skipped = latency && c.latent_ready && c.latent_ctx == Some(ctx);
            // The check (`Settings::check`): its residual at its potentials, its elements as they now stand, every
            // node's, is the one found the same way when it was marked ready, bit for bit, or something it reads has
            // changed unseen and it is solved. Found the same way: its solve's own residual sums its linear flows
            // through the stamp it kept, `J (x − x₀)`, in another order, and differed from a fresh one in its
            // fourteenth digit.
            if c.skipped && check && Some(c.residual_print(around)) != c.checked {
                self.misses += 1;
                c.skipped = false;
                c.unready();
            }
            if c.skipped {
                c.residual_here = Some(c.residual);
            }
        }
    }

    /// After a solve's Newton's method, before any short steps: which parts it left where they were.
    pub(super) fn mark_ready(&mut self) {
        if !self.settings.latency {
            return;
        }
        let (ctx, check) = (self.ctx, self.settings.check);
        let around = Around::new(&self.elements, &self.ctx, &self.settings);
        for c in &mut self.components {
            if c.skipped {
                continue;
            }
            let linear = c.known_nonlinear() == Some(false);
            // A linear part's solve is a step of iterative refinement from where it stood. It rests only once that
            // refinement has stagnated, its residual no longer halving from one solve to the next (the stopping rule
            // of iterative refinement: Moler, "Iterative refinement in floating point", J. ACM 14(2), 1967; Higham,
            // *Accuracy and Stability of Numerical Algorithms*, 2nd ed., section 12.1), for [`REFINE`] solves in a row:
            // then a further solve would move its currents by its rounding alone, as the baseline's every-step solve
            // does. A nonlinear part that converged where it stood is where a repeat would leave it, bit for bit.
            let [older, newer] = c.residuals;
            let stagnant = newer == 0.0 || newer >= 0.5 * older;
            let eligible = c.cooldown == 0
                && c.converged
                && (if linear { stagnant } else { c.last_iterations <= 1 && c.stable_points });
            c.calm = if eligible && c.latent_ctx == Some(ctx) { c.calm.saturating_add(1) } else { u32::from(eligible) };
            let need = if linear { REFINE } else { 1 };
            c.latent_ready = eligible && c.calm >= need;
            c.latent_ctx = Some(ctx);
            if check && c.latent_ready {
                c.checked = Some(c.residual_print(around));
            }
        }
    }

    /// A skipped part's port lines are the ones its last solve found: the same element states, potentials and
    /// factorisation give them again bit for bit. Takes them from the kept lines; returns the elements so served.
    pub(super) fn reuse_lines(&mut self) -> Vec<bool> {
        if !self.settings.latency {
            return Vec::new();
        }
        let mut served = vec![false; self.elements.len()];
        let kept = core::mem::take(&mut self.kept_lines);
        for line in kept {
            let skipped = self.components.get(line.component).is_some_and(|c| c.skipped);
            if skipped && let Some(s) = served.get_mut(line.element) {
                *s = true;
                self.lines.push(line);
            }
        }
        served
    }

    /// Keeps this step's port lines for the next step's skipped parts.
    pub(super) fn keep_lines(&mut self) {
        if self.settings.latency {
            self.kept_lines = core::mem::take(&mut self.lines);
            self.kept_groups = core::mem::take(&mut self.groups);
        } else {
            self.lines.clear();
            self.groups.clear();
        }
    }

    /// The commit's elements: each advances from its own terminals, side by side. In a latent part a steady element
    /// nothing has touched does not commit again; in a part that could be latent next step, every other element's
    /// stamp is compared before and after its commit.
    pub(super) fn commit_elements(&mut self, commits_per_task: usize) {
        let latency = self.settings.latency;
        if latency {
            // A part a commit's Newton finish moved, or whose short steps committed, is not latent, and if its solve
            // was skipped, its steady elements commit at where the finish moved it.
            for c in &mut self.components {
                if c.picked && c.last_iterations > 0 || c.commit_dt.is_some() {
                    c.unready();
                    c.skipped = false;
                }
            }
        }
        let any_track = latency && self.components.iter().any(|c| c.cooldown == 0);
        let changed: Vec<AtomicBool> =
            if any_track { (0..self.components.len()).map(|_| AtomicBool::new(false)).collect() } else { Vec::new() };
        let (ctx, x, owner) = (self.ctx, &self.x, &self.owner);
        // What the commit asks of each element's part, read once: whether it was skipped, whether its stamps are
        // compared, whether a linear network solved it by Newton's method, and its own step if it has one.
        let parts: Vec<PartCommit> = self
            .components
            .iter()
            .map(|c| PartCommit {
                skipped: latency && c.skipped,
                track: any_track && c.cooldown == 0,
                newton: c.newton,
                dt: c.commit_dt,
            })
            .collect();
        let (touched, steady, changed_ref) = (&self.touched, &self.steady, &changed);
        let parked = &self.parked;
        let (linear, x_start) = (self.settings.linear, &self.x_start);
        let commit_one = |(v_vec, from_vec, before, after): &mut (Vec<S>, Vec<S>, Stamp<S>, Stamp<S>),
                          (g, e): (usize, &mut Box<dyn Element<S>>)| {
            // A parked element stands outside the solve: its state waits for it to return.
            if parked.get(g).copied().unwrap_or(false) {
                return;
            }
            let part = owner.get(g).copied().unwrap_or(usize::MAX);
            let c = parts.get(part).copied().unwrap_or_default();
            let is_steady = latency && steady.get(g).copied().unwrap_or(false);
            if is_steady && c.skipped && touched.get(g).is_none_or(|&t| t & DIRTY == 0) {
                return;
            }
            let track = c.track && !is_steady && changed_ref.get(part).is_some_and(|b| !b.load(Ordering::Relaxed));
            if track {
                stamp_of(e.as_ref(), &ctx, x, v_vec, before);
            }
            let terms = e.terminals();
            let mut v_stack = [S::ZERO; 8];
            let v_slice = gather_terms(terms, x, &mut v_stack, v_vec);
            if linear && !c.newton {
                let mut f_stack = [S::ZERO; 8];
                let f_slice = gather_terms(terms, x_start, &mut f_stack, from_vec);
                e.commit_linear(&ctx, f_slice, v_slice);
                return;
            }
            match c.dt {
                Some(h) => e.commit(&Ctx { dt: kn_units::Seconds::new(h), ..ctx }, v_slice),
                None => e.commit(&ctx, v_slice),
            }
            if track {
                stamp_of(e.as_ref(), &ctx, x, v_vec, after);
                if !same(before, after)
                    && let Some(b) = changed_ref.get(part)
                {
                    b.store(true, Ordering::Relaxed);
                }
            }
        };
        if self.built && (1..=IN_TURN).contains(&self.awake.len()) {
            let mut state = (Vec::new(), Vec::new(), Stamp::default(), Stamp::default());
            for &g in &self.awake {
                if let Some(e) = self.elements.get_mut(g) {
                    commit_one(&mut state, (g, e));
                }
            }
        } else if self.settings.parallel && self.elements.len() > commits_per_task {
            self.elements
                .par_iter_mut()
                .enumerate()
                .with_min_len(commits_per_task)
                .for_each_init(|| (Vec::new(), Vec::new(), Stamp::default(), Stamp::default()), commit_one);
        } else {
            let mut state = (Vec::new(), Vec::new(), Stamp::default(), Stamp::default());
            for item in self.elements.iter_mut().enumerate() {
                commit_one(&mut state, item);
            }
        }
        if !latency {
            return;
        }
        for flag in &mut self.touched {
            *flag &= !DIRTY;
        }
        for (idx, c) in self.components.iter_mut().enumerate() {
            if changed.get(idx).is_some_and(|b| b.load(Ordering::Relaxed)) {
                c.unready();
                c.cooldown = c.backoff;
                c.backoff = (c.backoff * 2).min(LONGEST_COOLDOWN);
            } else if c.cooldown > 0 {
                c.cooldown -= 1;
                c.unready();
            } else {
                c.backoff = 1;
            }
        }
    }
}

/// Port lines kept from one step to the next.
pub(crate) type Kept<S> = Vec<PortLine<S>>;
