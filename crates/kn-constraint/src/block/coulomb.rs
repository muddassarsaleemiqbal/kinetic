//! Coulomb rows (`kn_articulation::Coulomb`, #112): a bounded or series row whose cap is `cohesion + mu N`, `N` the
//! push of another row solved in the same block, taken from the block's own answer. The block is solved with the caps
//! its normals' last impulses give, then again with the caps its answer gives, until they stand still (a fixed point,
//! as a projected Gauss–Seidel sweep's friction cone is: Catto, *Iterative Dynamics with Temporal Coherence*, GDC
//! 2005; Jean, *Comput. Methods Appl. Mech. Engrg.* 177, 1999), at most [`ROUNDS`] times. A row whose normal is in
//! another block keeps the cap in its kind, set from the step before.

use super::Terms;
use crate::rows::{Kind, Owner, Row};
use kn_articulation::ExternalKind;

/// The most times a block is solved again for its Coulomb rows' caps.
const ROUNDS: usize = 16;
/// The change of a cap, relative to the largest cap, at which the caps stand still.
const SETTLED: f64 = 1e-9;

/// A Coulomb row of a block and its normal, by their places in the block.
#[derive(Clone, Copy, Debug)]
pub(super) struct Couple {
    row: usize,
    normal: usize,
    mu: f64,
    cohesion: f64,
    /// A bounded row held at its cap over the last substep, biased: a steady force, half its impulse while biased
    /// (`external.rs`, `external_terms`).
    half: bool,
}

/// A block's Coulomb rows whose normals are in it.
pub(super) fn couples(rows: &[Row], block_rows: &[usize], relaxing: bool) -> Vec<Couple> {
    let place =
        |ei: usize| block_rows.iter().position(|&r| rows.get(r).is_some_and(|o| o.owner == Owner::External(ei)));
    let mut out = Vec::new();
    for (k, row) in block_rows.iter().enumerate().filter_map(|(k, &r)| rows.get(r).map(|row| (k, row))) {
        let Kind::External { kind, saturated, coulomb: Some(c), .. } = row.kind else { continue };
        let Some(normal) = place(c.normal) else { continue };
        let half = matches!(kind, ExternalKind::Bounded { .. }) && saturated && !relaxing;
        out.push(Couple { row: k, normal, mu: c.mu, cohesion: c.cohesion, half });
    }
    out
}

/// Sets each couple's bounds in `terms` from its normal's impulse in `x`, over a substep `h`; gives the largest change
/// of a bound and the largest bound.
fn set_caps(terms: &mut [Terms], couples: &[Couple], x: &[f64], h: f64) -> (f64, f64) {
    let (mut moved, mut most) = (0.0_f64, 0.0_f64);
    for c in couples {
        let push = kn_math::det::max(x.get(c.normal).copied().unwrap_or(0.0), 0.0);
        let cap = kn_math::det::max(h * c.cohesion + c.mu * push, 0.0);
        let hi = if c.half { 0.5 * cap } else { cap };
        if let Some(t) = terms.get_mut(c.row) {
            moved = kn_math::det::max(moved, (t.hi - hi).abs());
            most = kn_math::det::max(most, hi);
            t.lo = -hi;
            t.hi = hi;
        }
    }
    (moved, most)
}

/// The block's impulses by `solve` (its impulses for its rows' terms), each couple's cap from its normal's impulse in
/// the answer; the first solve's caps from `previous`, the impulses the block starts from.
pub(super) fn solve(
    terms: &[Terms],
    couples: &[Couple],
    (previous, h): (&[f64], f64),
    mut solve: impl FnMut(&[Terms]) -> Vec<f64>,
) -> Vec<f64> {
    if couples.is_empty() {
        return solve(terms);
    }
    let mut capped = terms.to_vec();
    set_caps(&mut capped, couples, previous, h);
    let mut x = solve(&capped);
    for _ in 0..ROUNDS {
        let (moved, most) = set_caps(&mut capped, couples, &x, h);
        if moved <= SETTLED * most {
            break;
        }
        x = solve(&capped);
    }
    x
}

/// How much of its cap each series row uses that is tied to a normal of the same `rows`, by its place among the externals: over the
/// substep `h`, both rows' impulses as the pass left them.
pub(crate) fn used(rows: &[Row], h: f64) -> Vec<(usize, f64)> {
    let push = |ei: usize| rows.iter().find(|r| r.owner == Owner::External(ei)).map(|r| r.lambda);
    let tied = rows.iter().filter_map(|row| match (row.kind, row.owner) {
        (Kind::External { kind: ExternalKind::Series { .. }, coulomb: Some(c), .. }, Owner::External(ei)) => {
            Some((ei, row.lambda, c))
        }
        _ => None,
    });
    tied.filter_map(|(ei, lambda, c)| {
        let cap = h * c.cohesion + c.mu * kn_math::det::max(push(c.normal)?, 0.0);
        Some((ei, if cap > 0.0 { lambda / cap } else { 1.0 }))
    })
    .collect()
}
