//! Which of a part's elements bend, sorted out once and kept, so that a stamp goes to those it has to evaluate and to the straight ones'
//! entries, and asks nothing of the rest.
//!
//! Every stamp once walked all the part's elements to skip those of the other kind, and multiplied the whole matrix's pattern by the
//! potentials' move for the few entries straight elements have: on scene E's hydraulics, 393 of 423 elements a part bending, that and the
//! sums below were half of a stamp.
//!
//! Nothing is added up twice either. A node's diagonal is what its diagonal entry in the matrix holds, and Newton's right-hand side is the
//! flows' sum turned round, as long as no element limits its step and is stamped elsewhere than at the potentials (`Limit`).

use super::laid::Laid;
use super::{Component, radial};
use crate::Scalar;
use crate::element::{Element, Limit};

/// A part's elements by whether they bend. Not saved: found again before the first solve after a load.
#[derive(Default)]
pub(super) struct Bends {
    /// Whether it is known.
    found: bool,
    /// The elements that bend and those that do not, by their places in the part.
    pub(super) bent: Vec<usize>,
    pub(super) straight: Vec<usize>,
    /// The straight elements' matrix entries, row by row: row, column (unknowns) and slot.
    entries: Vec<(usize, usize, usize)>,
    /// Whether any bent element limits its step.
    pub(super) limits: bool,
    /// The bent elements laid out to be stamped, where none limits its step.
    pub(super) laid: Laid,
}

impl Bends {
    /// An element was found to bend that did not, or the other way round: they are sorted out again before the next stamp.
    pub(super) fn forget(&mut self) {
        self.found = false;
    }

    /// `y = A x`, `A` the straight elements' matrix, stored in `values`: `y` holds a nought for each unknown before.
    pub(super) fn multiply<S: Scalar>(&self, values: &[S], x: &[S], y: &mut [S]) {
        for &(row, col, slot) in &self.entries {
            if let (Some(sum), Some(&a), Some(&x)) = (y.get_mut(row), values.get(slot), x.get(col)) {
                *sum += a * x;
            }
        }
    }
}

impl<S: Scalar> Component<S> {
    /// Asks every element afresh whether it bends, before a solve. An element can begin bending in the middle of a
    /// run: a fuse that blows strikes an arc, and its law is a straight gap before and a knee after
    /// (`docs/decisions.md` §1114). Found once and kept, as they were, the flags leave such a part straight for
    /// ever, so its solve is the single linear one, a step it cannot balance never reaches Newton's method, and the
    /// network reports it unconverged every step from then on (the fuzzer's seed 2000274: an arc drawing 96 A with
    /// the battery behind it giving none).
    pub(super) fn ask_what_bends(&mut self, all: &[Box<dyn Element<S>>]) {
        let (mut any, mut changed) = (false, false);
        for (flag, &g) in self.nl_flags.iter_mut().zip(&self.elements) {
            let bends = all.get(g).is_some_and(|e| e.nonlinear());
            changed |= *flag != bends;
            *flag = bends;
            any |= bends;
        }
        self.nonlinear = Some(any);
        if changed {
            self.plan_again(all);
            self.bends.forget();
        }
    }

    /// A radial part's elements sorted out afresh for its own path too ([`radial`]), which goes back only to those that bend: an arc it held for
    /// straight took the one solve made where it had not yet struck, and in that step passed 20 kA that nothing gave it.
    pub(super) fn plan_again(&mut self, all: &[Box<dyn Element<S>>]) {
        if let Some(plan) = self.radial.take() {
            self.radial = plan
                .bent_again(&self.elements, &self.terms, &self.nl_flags)
                .or_else(|| radial::plan(self.nodes.len(), &self.elements, all, &self.terms, &self.nl_flags));
        }
    }

    /// The part's elements sorted out as they were last asked, if they are not yet: only the general solver reads it, so a part
    /// that stays on its radial path never pays for it.
    pub(super) fn know_what_bends(&mut self, all: &[Box<dyn Element<S>>]) {
        if !self.bends.found {
            self.sort_out(all);
        }
    }

    fn sort_out(&mut self, all: &[Box<dyn Element<S>>]) {
        let b = &mut self.bends;
        b.found = true;
        b.bent.clear();
        b.straight.clear();
        b.entries.clear();
        b.limits = false;
        for (k, (&flag, &g)) in self.nl_flags.iter().zip(&self.elements).enumerate() {
            if flag {
                b.bent.push(k);
                b.limits |= all.get(g).is_some_and(|e| e.limiting() != Limit::None);
                continue;
            }
            b.straight.push(k);
            let (Some(t), Some(slots)) = (self.terms.get(k), self.slots.get(k)) else { continue };
            let places = t.iter().flat_map(|&row| t.iter().map(move |&col| (row, col)));
            for ((row, col), &slot) in places.zip(slots).filter(|(_, slot)| **slot != usize::MAX) {
                b.entries.push((row - 1, col - 1, slot));
            }
        }
        b.laid.clear();
        for &k in b.bent.iter().filter(|_| !b.limits) {
            if let (Some(&g), Some(t), Some(slots)) = (self.elements.get(k), self.terms.get(k), self.slots.get(k)) {
                b.laid.push(g, t, slots);
            }
        }
        // The slots go row by row, each row's columns in order, so the sums come out as the whole pattern's do.
        b.entries.sort_unstable_by_key(|&(_, _, slot)| slot);
        b.entries.dedup();
    }
}
