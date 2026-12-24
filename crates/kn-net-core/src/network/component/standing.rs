//! A large linear part's stamp made from the last one: only its elements that may have changed are stamped again.
//!
//! In a town of 17,000 cables one breaker opens. Every other element's Jacobian is what it was, the elements' flows at
//! the potentials the last solve ended on are known from its residual, and the factorisation needs only the changed
//! rows (`Lu::rewrite`). So the entries and the sums of flows the changed elements add to are summed again, from every
//! element that adds to them and in the elements' order, and nothing else is touched: the matrix, the residual and the
//! right-hand side come out as a whole stamp's, bit for bit. A step after a switching spent half its time stamping
//! cables that had not changed.
//!
//! With `Settings::check` each such stamp, and each large part's sum of flows, is compared with one made whole.
//!
//! What may have changed is what exact latency already keeps count of (`network/latency.rs`): the elements handed out
//! to change, those whose commit may change their stamp (`Element::steady` false), those on a store, and all of them if
//! the step or the frequency is another.

use rayon::prelude::*;

use super::{Around, Component, add_flows, evaluate_at};
use crate::Scalar;
use crate::element::Ctx;
use kn_sparse::Lu;

/// The unknowns from which a part keeps its stamp: below it a whole stamp costs less than the bookkeeping.
const LARGE: usize = 1000;
/// The most of its elements stamped again, as one in this many; past it the whole part is.
const FEW: usize = 8;
/// The elements a part's flows are summed side by side from, and those a task takes.
const MANY: usize = 4096;
const TASK: usize = 512;

/// What the last solve left.
#[derive(Default)]
pub(super) struct Standing<S: Scalar> {
    /// The step and frequency it was made at; `None` if there is nothing to start from.
    ctx: Option<Ctx>,
    /// The potentials it ended on, and every element's flows into each local node there.
    x: Vec<S>,
    sums: Vec<S>,
    /// The elements (by their place in the part) that may change by themselves at a commit, each with its
    /// `Element::stamp_key` at the solve.
    loose: Vec<(usize, Option<u64>)>,
    /// The elements on each local node: `on[starts[n]..starts[n + 1]]`, ascending; found once.
    starts: Vec<usize>,
    on: Vec<usize>,
    /// Scratch: each matrix slot's new sum where `marks` says it is summed again, and the slots marked.
    fresh: Vec<S>,
    marks: Vec<bool>,
    slots: Vec<usize>,
}

impl<S: Scalar> Standing<S> {
    /// Another stamp is being made: there is nothing to start from until [`Component::stand`].
    pub(super) fn fall(&mut self) {
        self.ctx = None;
    }

    /// Finds which elements lie on each of `nodes` local nodes.
    fn index(&mut self, nodes: usize, terms: &[Vec<usize>]) {
        let mut on: Vec<Vec<usize>> = vec![Vec::new(); nodes];
        for (k, t) in terms.iter().enumerate() {
            for &n in t.iter().filter(|&&n| n != 0) {
                if let Some(list) = on.get_mut(n)
                    && list.last() != Some(&k)
                {
                    list.push(k);
                }
            }
        }
        self.starts.clear();
        self.on.clear();
        for list in on {
            self.starts.push(self.on.len());
            self.on.extend(list);
        }
        self.starts.push(self.on.len());
    }

    /// The elements on local node `n`.
    fn at(&self, n: usize) -> &[usize] {
        let (Some(&a), Some(&b)) = (self.starts.get(n), self.starts.get(n + 1)) else { return &[] };
        self.on.get(a..b).unwrap_or(&[])
    }
}

impl<S: Scalar> Component<S> {
    /// Keeps the solve just made, whose residual was found last, for the next to start from.
    pub(super) fn stand(&mut self, around: Around<'_, S>) {
        if !around.latency || !around.lean || self.nodes.len() < LARGE {
            return;
        }
        let mut s = core::mem::take(&mut self.standing);
        if s.starts.is_empty() {
            s.index(self.x.len(), &self.terms);
        }
        // An element handed out may have become one that changes by itself (a motor given a flux of its own).
        if s.loose.is_empty() || !self.handed.is_empty() {
            let loose = |g: &usize| around.all.get(*g).is_some_and(|e| !e.steady() || e.store().is_some());
            s.loose = self.elements.iter().enumerate().filter(|(_, g)| loose(g)).map(|(k, _)| (k, None)).collect();
        }
        for (k, key) in &mut s.loose {
            *key = self.elements.get(*k).and_then(|&g| around.all.get(g)).and_then(|e| e.stamp_key());
        }
        s.x.clone_from(&self.x);
        s.sums.clone_from(&self.work.sums);
        s.ctx = Some(*around.ctx);
        self.standing = s;
    }

    /// The elements (by their place in the part, ascending) that may have changed since the solve [`Component::stand`]
    /// kept: of the loose ones, those `moved` says so of from their key at that solve.
    fn maybe_changed(&self, moved: impl Fn(usize, Option<u64>) -> bool) -> Vec<usize> {
        let loose = self.standing.loose.iter();
        let mut changed: Vec<usize> = loose.filter(|&&(k, key)| moved(k, key)).map(|&(k, _)| k).collect();
        changed.extend(self.handed.iter().filter_map(|g| self.elements.binary_search(g).ok()));
        changed.sort_unstable();
        changed.dedup();
        changed
    }

    /// Whether any element bends now, asked of those alone that may have changed since a solve that found none did;
    /// `false`, with nothing done, if there is no such solve.
    pub(super) fn ask_the_changed(&mut self, around: Around<'_, S>) -> bool {
        if self.standing.ctx.is_none() || self.nonlinear != Some(false) {
            return false;
        }
        for k in self.maybe_changed(|_, _| true) {
            let bends = self.elements.get(k).and_then(|&g| around.all.get(g)).is_some_and(|e| e.nonlinear());
            if let Some(flag) = self.nl_flags.get_mut(k) {
                *flag = bends;
            }
            if bends {
                self.nonlinear = Some(true);
            }
        }
        true
    }

    /// The stamp of a linear solve ([`Component::stamp`] with nothing kept) made from the last one's: `lu` holds the
    /// matrix and `b` the right-hand side as it would leave them. `false`, with nothing done, if there is none to start
    /// from or too much has changed.
    pub(super) fn restamp(&mut self, lu: &mut Lu<S>, around: Around<'_, S>, b: &mut Vec<S>) -> bool {
        if self.standing.ctx != Some(*around.ctx) || !around.latency || !same_bits(&self.x, &self.standing.x) {
            return false;
        }
        // One whose key is what it was at that solve reads the same state, a breaker no commit has opened.
        let element = |k: usize| self.elements.get(k).and_then(|&g| around.all.get(g));
        let changed = self.maybe_changed(|k, key| key.is_none() || element(k).and_then(|e| e.stamp_key()) != key);
        if changed.len() * FEW > self.elements.len() {
            return false;
        }
        let mut s = core::mem::take(&mut self.standing);
        self.sum_again(&mut s, lu, around, &changed);
        b.clear();
        // Written as the whole stamp's arithmetic goes: the flows taken from zero, then the shunt's.
        b.extend(
            self.domains.iter().zip(&s.sums).zip(&self.x).skip(1).zip(&self.shunts).map(|(((d, &sum), &x), &shunt)| {
                S::ZERO - sum - if d.conserves() { S::ZERO } else { S::real(shunt) * x }
            }),
        );
        self.standing = s;
        self.counts.stamps += 1;
        self.linear_kept = false;
        self.cached = false;
        self.limited = false;
        true
    }

    /// A whole stamp in place of the one [`Component::restamp`] made, counted as a miss if any number of it is another.
    pub(super) fn check_restamp(&mut self, lu: &mut Lu<S>, around: Around<'_, S>, b: &mut Vec<S>) {
        let (matrix, rhs) = (lu.values().to_vec(), b.clone());
        self.stamp(lu, around, false, b);
        self.misses += u64::from(!same_bits(&matrix, lu.values()) || !same_bits(&rhs, b));
    }

    /// Sums again the matrix entries, the shunts and the flows that the elements `changed` add to, from every element on
    /// their nodes.
    fn sum_again(&mut self, s: &mut Standing<S>, lu: &mut Lu<S>, around: Around<'_, S>, changed: &[usize]) {
        s.fresh.resize(lu.stored(), S::ZERO);
        s.marks.resize(lu.stored(), false);
        s.slots.clear();
        let mut nodes = Vec::new();
        for &k in changed {
            nodes.extend(self.terms.get(k).map_or(&[][..], Vec::as_slice).iter().copied().filter(|&n| n != 0));
            for &slot in self.slots.get(k).map_or(&[][..], Vec::as_slice) {
                if let Some(mark) = s.marks.get_mut(slot).filter(|m| !**m) {
                    *mark = true;
                    s.slots.push(slot);
                }
            }
        }
        nodes.sort_unstable();
        nodes.dedup();
        let diagonal = &mut self.linear.diagonal;
        let mut near = Vec::new();
        for &n in &nodes {
            near.extend_from_slice(s.at(n));
            for v in [s.sums.get_mut(n), diagonal.get_mut(n - 1)].into_iter().flatten() {
                *v = S::ZERO;
            }
        }
        near.sort_unstable();
        near.dedup();
        let w = &mut self.work;
        for &k in &near {
            let (Some(t), Some(slots)) = (self.terms.get(k), self.slots.get(k)) else { continue };
            let Some(e) = self.elements.get(k).and_then(|&g| around.all.get(g)) else { continue };
            evaluate_at(&self.x, e.as_ref(), around.ctx, t, (&mut w.v, &mut w.f, &mut w.j));
            let n = t.len();
            for (r, &row) in t.iter().enumerate().filter(|(_, row)| nodes.binary_search(row).is_ok()) {
                if let (Some(sum), Some(&f)) = (s.sums.get_mut(row), w.f.get(r)) {
                    *sum += f;
                }
                for (c, &col) in t.iter().enumerate() {
                    let jrc = w.j.get(r * n + c).copied().unwrap_or(S::ZERO);
                    let slot = slots.get(r * n + c).copied().unwrap_or(usize::MAX);
                    if s.marks.get(slot) == Some(&true)
                        && let Some(v) = s.fresh.get_mut(slot)
                    {
                        *v += jrc;
                    }
                    if col == row
                        && let Some(d) = diagonal.get_mut(row - 1)
                    {
                        *d += jrc;
                    }
                }
            }
        }
        for &n in &nodes {
            let (Some(d), Some(y)) = (self.domains.get(n), diagonal.get(n - 1)) else { continue };
            let shunt = d.gmin() + d.shunt_per_diagonal() * y.magnitude();
            if let Some(kept) = self.shunts.get_mut(n - 1) {
                *kept = shunt;
            }
            if let Some(v) = self.diagonal.get(n - 1).and_then(|&slot| s.fresh.get_mut(slot)) {
                *v += S::real(shunt);
            }
        }
        lu.revise();
        for &slot in &s.slots {
            if let (Some(v), Some(mark)) = (s.fresh.get_mut(slot), s.marks.get_mut(slot)) {
                lu.rewrite(slot, *v);
                (*v, *mark) = (S::ZERO, false);
            }
        }
    }

    /// Every element's flows at the present potentials, summed at each local node into `work.sums`: found side by side in
    /// a large part, each node's then summed in the elements' order as they are in a small one.
    pub(super) fn sum_flows(&mut self, around: Around<'_, S>) {
        if self.elements.len() < MANY {
            self.sum_flows_in_turn(around);
            return;
        }
        let x = &self.x;
        if self.gathered.starts.len() != x.len() + 1 {
            self.gathered = Gathered::new(x.len(), &self.terms);
        }
        let Gathered { starts, from, tasks, flows } = &mut self.gathered;
        let elements = self.elements.par_chunks(TASK).zip(self.terms.par_chunks(TASK));
        cut(flows, tasks).into_par_iter().zip(elements).with_max_len(1).for_each(|(into, elements)| {
            flows_of(x, around, elements, into);
        });
        let (flows, sums) = (&*flows, &mut self.work.sums);
        sums.clear();
        sums.resize(x.len(), S::ZERO);
        sums.par_iter_mut().zip(starts.par_windows(2)).with_min_len(TASK).for_each(|(sum, ends)| {
            let run = ends.first().zip(ends.get(1)).and_then(|(&a, &b)| from.get(a..b));
            for &k in run.unwrap_or(&[]) {
                *sum += flows.get(k).copied().unwrap_or(S::ZERO);
            }
        });
        if around.check {
            let found = self.work.sums.clone();
            self.sum_flows_in_turn(around);
            // The reference's own sum is nobody's equation.
            let same = same_bits(found.get(1..).unwrap_or(&[]), self.work.sums.get(1..).unwrap_or(&[]));
            self.misses += u64::from(!same);
        }
    }

    /// [`Component::sum_flows`], one element after another.
    fn sum_flows_in_turn(&mut self, around: Around<'_, S>) {
        let (w, x) = (&mut self.work, &self.x);
        w.sums.clear();
        w.sums.resize(x.len(), S::ZERO);
        for (&g, t) in self.elements.iter().zip(&self.terms) {
            let Some(e) = around.all.get(g) else { continue };
            evaluate_at(x, e.as_ref(), around.ctx, t, (&mut w.v, &mut w.f, &mut w.j));
            add_flows(&mut w.sums, t, &w.f);
        }
    }
}

/// A large part's elements' flows, and where each node's are among them.
#[derive(Default)]
pub(super) struct Gathered<S: Scalar> {
    /// Local node `n`'s flows, in the elements' order: `flows[k]` for `k` in `from[starts[n]..starts[n + 1]]`.
    starts: Vec<usize>,
    from: Vec<usize>,
    /// Each task's length of `flows`.
    tasks: Vec<usize>,
    /// Every element's flows, one element after another.
    flows: Vec<S>,
}

impl<S: Scalar> Gathered<S> {
    /// For a part of `nodes` local nodes whose elements are on `terms`.
    fn new(nodes: usize, terms: &[Vec<usize>]) -> Self {
        let mut of: Vec<Vec<usize>> = vec![Vec::new(); nodes];
        for (k, &n) in terms.iter().flatten().enumerate() {
            if let Some(list) = of.get_mut(n) {
                list.push(k);
            }
        }
        let (mut starts, mut from) = (vec![0], Vec::new());
        for list in of {
            from.extend(list);
            starts.push(from.len());
        }
        let tasks = terms.chunks(TASK).map(|c| c.iter().map(Vec::len).sum()).collect();
        Self { starts, flows: vec![S::ZERO; from.len()], from, tasks }
    }
}

/// `v` cut into pieces of the lengths `long`.
fn cut<'a, S>(mut v: &'a mut [S], long: &[usize]) -> Vec<&'a mut [S]> {
    let mut out = Vec::with_capacity(long.len());
    for &n in long {
        let Some((piece, rest)) = v.split_at_mut_checked(n) else { return out };
        out.push(piece);
        v = rest;
    }
    out
}

/// The flows of `elements` on `terms` at the potentials `x`, one after another, into `into`.
fn flows_of<S: Scalar>(
    x: &[S],
    around: Around<'_, S>,
    (elements, terms): (&[usize], &[Vec<usize>]),
    mut into: &mut [S],
) {
    let (mut v, mut j) = (Vec::new(), Vec::new());
    for (&g, t) in elements.iter().zip(terms) {
        let Some((f, rest)) = into.split_at_mut_checked(t.len()) else { return };
        into = rest;
        v.clear();
        v.extend(t.iter().map(|&k| x.get(k).copied().unwrap_or(S::ZERO)));
        f.fill(S::ZERO);
        if let Some(e) = around.all.get(g) {
            e.flows(around.ctx, &v, f, &mut j);
        }
    }
}

/// Whether two lists of numbers are the same, bit for bit.
fn same_bits<S: Scalar>(a: &[S], b: &[S]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.parts().map(f64::to_bits) == y.parts().map(f64::to_bits))
}
