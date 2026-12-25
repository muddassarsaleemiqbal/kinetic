//! A part's bent elements laid out side by side, for the stamps that go through them again and again.
//!
//! Each Newton pass evaluates every element that bends and adds it in at its nodes and its places in the matrix. Those stood in five
//! lists of lists, looked up for every element of every pass: on a yard's 64 parts of 420 elements and 160 nodes, 195 instructions an element beside
//! the 240 that evaluate and add it, in as many different places of the memory (decisions §1602). Here they stand one after another in
//! the order they are stamped in, with the same arithmetic.
//!
//! Only for a part none of whose elements limits its step (`Bends::limits`): the others are stamped away from the potentials at times,
//! and keep the general way (`fixed.rs`).

use kn_sparse::Lu;

use crate::Scalar;
use crate::element::{Ctx, Element};

/// The elements, and their terminals and matrix places. Not saved: laid out again with the lists they come from.
#[derive(Default)]
pub(super) struct Laid {
    elements: Vec<One>,
    /// Each element's terminals, by the part's nodes, and then its matrix places, row by row; past the end for one it has not.
    places: Vec<u32>,
}

/// One element: its index in the network, how many terminals it has, and where its places begin.
struct One {
    element: usize,
    terminals: usize,
    from: usize,
}

/// Room for an element's potentials, flows and Jacobian, where it has a number of terminals that is not usual.
pub(super) type Room<'r, S> = (&'r mut Vec<S>, &'r mut Vec<S>, &'r mut Vec<S>);

/// A place as an index; one past the end stays so.
fn index(place: u32) -> usize {
    usize::try_from(place).unwrap_or(usize::MAX)
}

impl Laid {
    pub(super) fn clear(&mut self) {
        self.elements.clear();
        self.places.clear();
    }

    /// Adds the network's element `element` with its `terms` and `slots`.
    pub(super) fn push(&mut self, element: usize, terms: &[usize], slots: &[usize]) {
        self.elements.push(One { element, terminals: terms.len(), from: self.places.len() });
        self.places.extend(terms.iter().chain(slots).map(|&k| u32::try_from(k).unwrap_or(u32::MAX)));
    }

    /// Every element stamped at the potentials `x`: its flows added to `sums`, its Jacobian into `lu`.
    pub(super) fn stamp<S: Scalar>(
        &self,
        (all, ctx): (&[Box<dyn Element<S>>], &Ctx),
        x: &[S],
        (sums, lu): (&mut [S], &mut Lu<S>),
        room: Room<'_, S>,
    ) {
        for one in &self.elements {
            let (Some(e), Some(places)) = (all.get(one.element), self.places.get(one.from..)) else { continue };
            let (from, into) = ((e.as_ref(), ctx, x, places), (&mut *sums, &mut *lu));
            match one.terminals {
                1 => stamp::<S, 1, 1>(from, into),
                2 => stamp::<S, 2, 4>(from, into),
                3 => stamp::<S, 3, 9>(from, into),
                4 => stamp::<S, 4, 16>(from, into),
                6 => stamp::<S, 6, 36>(from, into),
                n => stamp_long(n, from, into, (&mut *room.0, &mut *room.1, &mut *room.2)),
            }
        }
    }
}

/// An element, what it is evaluated in and at, and its places from its own on.
type From<'a, S> = (&'a dyn Element<S>, &'a Ctx, &'a [S], &'a [u32]);

/// Stamps an element with `N` terminals (`NN` = `N²`), on the stack.
fn stamp<S: Scalar, const N: usize, const NN: usize>(
    (e, ctx, x, places): From<'_, S>,
    (sums, lu): (&mut [S], &mut Lu<S>),
) {
    let Some((terms, rest)) = places.split_first_chunk::<N>() else { return };
    let Some(slots) = rest.first_chunk::<NN>() else { return };
    let v = terms.map(|k| x.get(index(k)).copied().unwrap_or(S::ZERO));
    let (mut f, mut j) = ([S::ZERO; N], [S::ZERO; NN]);
    e.eval(ctx, &v, &mut f, &mut j);
    add((terms, &f), (slots, &j), (sums, lu));
}

/// Stamps an element with `n` terminals, in `room`.
fn stamp_long<S: Scalar>(
    n: usize,
    (e, ctx, x, places): From<'_, S>,
    into: (&mut [S], &mut Lu<S>),
    (v, f, j): Room<'_, S>,
) {
    let (Some(terms), Some(slots)) = (places.get(..n), places.get(n..n + n * n)) else { return };
    v.clear();
    v.extend(terms.iter().map(|&k| x.get(index(k)).copied().unwrap_or(S::ZERO)));
    f.clear();
    f.resize(n, S::ZERO);
    j.clear();
    j.resize(n * n, S::ZERO);
    e.eval(ctx, v, f, j);
    add((terms, f), (slots, j), into);
}

/// Adds an element's flows at its terminals and its Jacobian at its places. The reference's rows and columns have none.
fn add<S: Scalar>(
    (terms, flows): (&[u32], &[S]),
    (slots, jacobian): (&[u32], &[S]),
    (sums, lu): (&mut [S], &mut Lu<S>),
) {
    for (&k, &flow) in terms.iter().zip(flows) {
        if let Some(sum) = sums.get_mut(index(k)) {
            *sum += flow;
        }
    }
    for (&slot, &value) in slots.iter().zip(jacobian) {
        lu.add_at(index(slot), value);
    }
}
