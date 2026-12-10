//! Small helpers elements use to fill their flows and Jacobians.

use crate::Scalar;

/// `v[k] += x`, ignoring an index out of range.
pub(crate) fn add<S: Scalar>(v: &mut [S], k: usize, x: S) {
    if let Some(e) = v.get_mut(k) {
        *e += x;
    }
}

/// `v[k]`, or zero out of range.
pub(crate) fn at<S: Scalar>(v: &[S], k: usize) -> S {
    v.get(k).copied().unwrap_or(S::ZERO)
}

/// A branch from terminal `p` to terminal `q` of an `n`-terminal element carrying `i` (from `p` to `q`), with
/// `g = ∂i/∂(v_p − v_q)`.
pub(crate) fn between<S: Scalar>(flows: &mut [S], jac: &mut [S], n: usize, (p, q): (usize, usize), i: S, g: S) {
    add(flows, p, i);
    add(flows, q, S::ZERO - i);
    add(jac, p * n + p, g);
    add(jac, p * n + q, S::ZERO - g);
    add(jac, q * n + p, S::ZERO - g);
    add(jac, q * n + q, g);
}

/// A flow `i` from terminal `p` into the element (to the reference inside it), with `g = ∂i/∂v_p`.
pub(crate) fn shunt<S: Scalar>(flows: &mut [S], jac: &mut [S], n: usize, p: usize, i: S, g: S) {
    add(flows, p, i);
    add(jac, p * n + p, g);
}

/// `(x + √(x² + ε²)) / 2`: a smooth `max(x, 0)` with its derivative, for valves opening past a set point.
pub(crate) fn soft_positive(x: f64, eps: f64) -> (f64, f64) {
    let r = libm::sqrt(x * x + eps * eps);
    (0.5 * (x + r), 0.5 * (1.0 + x / r))
}
