//! Small helpers the domain crates' elements use to fill their flows and Jacobians.

use crate::Scalar;
use crate::element::{Branch, Ctx, Element, Line};

/// `v[k] += x`, ignoring an index out of range.
pub fn add<S: Scalar>(v: &mut [S], k: usize, x: S) {
    if let Some(e) = v.get_mut(k) {
        *e += x;
    }
}

/// `v[k]`, or zero out of range.
pub fn at<S: Scalar>(v: &[S], k: usize) -> S {
    v.get(k).copied().unwrap_or(S::ZERO)
}

/// A branch from terminal `p` to terminal `q` of an `n`-terminal element carrying `i` (from `p` to `q`), with
/// `g = ∂i/∂(v_p − v_q)`.
pub fn between<S: Scalar>(flows: &mut [S], jac: &mut [S], n: usize, (p, q): (usize, usize), i: S, g: S) {
    add(flows, p, i);
    add(flows, q, S::ZERO - i);
    add(jac, p * n + p, g);
    add(jac, p * n + q, S::ZERO - g);
    add(jac, q * n + p, S::ZERO - g);
    add(jac, q * n + q, g);
}

/// A flow `i` from terminal `p` into the element (to the reference inside it), with `g = ∂i/∂v_p`.
pub fn shunt<S: Scalar>(flows: &mut [S], jac: &mut [S], n: usize, p: usize, i: S, g: S) {
    add(flows, p, i);
    add(jac, p * n + p, g);
}

/// The branch of slope `g` carrying `i`.
pub const fn line<S: Scalar>(i: S, g: S) -> Line<S> {
    Line { flow: i, slope: g }
}

/// A plain conductance `g` across the terminals `(p, q)` at the potentials `v`.
pub fn conductance<S: Scalar>(v: &[S], (p, q): (usize, usize), g: S) -> Line<S> {
    line(g * (at(v, p) - at(v, q)), g)
}

/// [`Element::eval`] of an element that gives its [`Element::lines`], from them.
#[inline(always)]
pub fn whole<S: Scalar, E: Element<S>>(e: &E, ctx: &Ctx, v: &[S], flows: &mut [S], jac: &mut [S]) {
    let mut lines = [Line::default(); 2];
    if !e.lines(ctx, v, &mut lines) {
        return;
    }
    let n = v.len();
    for (branch, l) in e.branches().iter().zip(&lines) {
        match *branch {
            Branch::Pair(p, q) => between(flows, jac, n, (p, q), l.flow, l.slope),
            Branch::Shunt(p) => shunt(flows, jac, n, p, l.flow, l.slope),
        }
    }
}

/// `(x + √(x² + ε²)) / 2`: a smooth `max(x, 0)` with its derivative, for valves opening past a set point.
pub fn soft_positive(x: f64, eps: f64) -> (f64, f64) {
    let r = libm::sqrt(x * x + eps * eps);
    (0.5 * (x + r), 0.5 * (1.0 + x / r))
}
