//! A nonlinear element's stamp for a fixed number of terminals: the same evaluation and the same sums, in the same
//! order, as the general loop in `Component::stamp`, with its potentials, flows and Jacobian on the stack. The general
//! loop clears and refills growable scratch vectors for every element of every Newton pass; for the one-, two-,
//! three-, four- and six-terminal elements of a hydraulic circuit (volumes, hoses, cylinders, valves) that bookkeeping
//! was a sixth of a crane's network step (spike N, `docs/research/spikes/net-RESULTS.md`: 1.19 times on a crane's
//! hydraulics, every committed pressure the same to the bit).

use kn_sparse::Lu;

use crate::Scalar;
use crate::element::{Ctx, Element, Limit};

/// Where an element's stamp goes: the matrix, the node diagonals and flow sums (both indexed by node, the reference
/// at 0 in `sums`, absent from `diag`), Newton's right-hand side, and whether a junction limited its step.
pub(super) struct Into<'a, S: Scalar> {
    pub(super) lu: &'a mut Lu<S>,
    pub(super) diag: &'a mut [S],
    pub(super) sums: &'a mut [S],
    pub(super) b: &'a mut [S],
    pub(super) limited: &'a mut bool,
}

/// What the element is stamped from: the network's context, the component's potentials, the element's terminals and
/// matrix slots, and its last linearised potentials and its trial (both for a limiting element).
pub(super) struct From<'a, S: Scalar> {
    pub(super) ctx: &'a Ctx,
    pub(super) x: &'a [S],
    pub(super) terms: &'a [usize],
    pub(super) slots: &'a [usize],
    pub(super) last: &'a [S],
}

/// Stamps `e` as `Component::stamp` does if it has one, two, three, four or six terminals; `false` (nothing done)
/// otherwise.
pub(super) fn stamp_any<S: Scalar>(
    e: &dyn Element<S>,
    from: &From<'_, S>,
    trial: &mut Vec<S>,
    into: &mut Into<'_, S>,
) -> bool {
    match from.terms.len() {
        1 => stamp::<S, 1, 1>(e, from, trial, into),
        2 => stamp::<S, 2, 4>(e, from, trial, into),
        3 => stamp::<S, 3, 9>(e, from, trial, into),
        4 => stamp::<S, 4, 16>(e, from, trial, into),
        6 => stamp::<S, 6, 36>(e, from, trial, into),
        _ => false,
    }
}

/// Stamps `e` as `Component::stamp` does, if it has `N` terminals (`NN` = `N²`); `false` (nothing done) otherwise.
fn stamp<S: Scalar, const N: usize, const NN: usize>(
    e: &dyn Element<S>,
    from: &From<'_, S>,
    trial: &mut Vec<S>,
    into: &mut Into<'_, S>,
) -> bool {
    let Ok(t) = <&[usize; N]>::try_from(from.terms) else { return false };
    if NN != N * N {
        return false;
    }
    let v0: [S; N] = core::array::from_fn(|k| t.get(k).and_then(|&n| from.x.get(n)).copied().unwrap_or(S::ZERO));
    let mut v = v0;
    // A junction that limits its step is stamped where it limited to, and its flows at `x` itself are evaluated again
    // for the residual.
    let limiting = e.limiting();
    let mut at_x = false;
    if limiting != Limit::None && from.last.len() == N {
        e.limit(from.last, &mut v);
        at_x = v != v0;
        *into.limited |= at_x && limiting == Limit::Junction;
    }
    if limiting != Limit::None {
        trial.clear();
        trial.extend_from_slice(&v);
    }
    let (mut f, mut j) = ([S::ZERO; N], [S::ZERO; NN]);
    e.eval(from.ctx, &v, &mut f, &mut j);
    let flows = if at_x {
        let (mut fx, mut jx) = ([S::ZERO; N], [S::ZERO; NN]);
        e.eval(from.ctx, &v0, &mut fx, &mut jx);
        fx
    } else {
        f
    };
    for (&k, &fi) in t.iter().zip(&flows) {
        if let Some(s) = into.sums.get_mut(k) {
            *s += fi;
        }
    }
    for (r, (&row, (&fr, jr))) in t.iter().zip(f.iter().zip(j.as_chunks::<N>().0)).enumerate() {
        if row == 0 {
            continue;
        }
        let mut rhs = S::ZERO - fr;
        for (c, ((&col, &jrc), (&before, &at))) in t.iter().zip(jr).zip(v0.iter().zip(&v)).enumerate() {
            if at_x {
                rhs -= jrc * (before - at);
            }
            if col != 0 {
                into.lu.add_at(from.slots.get(r * N + c).copied().unwrap_or(usize::MAX), jrc);
            }
            if col == row
                && let Some(d) = into.diag.get_mut(row - 1)
            {
                *d += jrc;
            }
        }
        if let Some(bi) = into.b.get_mut(row - 1) {
            *bi += rhs;
        }
    }
    true
}
