//! A ball joint's dry friction: one torque of so much, against its turn, on three rows. Bounded each for itself, the three held
//! up to 1.73 times what the joint has, by how the turn lay to the axes; turned the axis of a ball that ran down; and held a
//! ball that spun about one axis against any push about another, where a real one's friction is all spent on its spin and
//! lets it go (decision 1571).
//!
//! The rows are solved free first. Where that asks for no more than the joint has, it sticks. Else it slides, with all it has
//! against its slip `w`: the least of the block's convex energy on the sphere `|x| <= T`, found as a sliding pair's is on its
//! ellipse (`series.rs`, `stepped`; Parikh and Boyd, *Proximal Algorithms*, 2014, §4.2).

use super::Terms;
use crate::rows::{Kind, Owner, Row, Slid};

/// The most steps a ball's slide is turned by.
const STEPS: usize = 64;
/// The change of a ball's friction, as a share of all it has, at which it stands still.
const SETTLED: f64 = 1e-9;

/// A ball joint's friction in a block: its three rows' places, and the most impulse they may have together.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Ball {
    rows: [usize; 3],
    most: f64,
    /// It gives half of what it has while biased, having slid over the last substep (`Slid`).
    half: bool,
}

impl Ball {
    /// Whether the block's row at `k` is one of its.
    pub(super) fn has(&self, k: usize) -> bool {
        self.rows.contains(&k)
    }
}

/// The balls whose friction is in a block. `most` says what a joint's friction may give over the substep.
pub(super) fn balls(
    rows: &[Row],
    block_rows: &[usize],
    relaxing: bool,
    most: impl Fn(usize) -> Option<f64>,
) -> Vec<Ball> {
    let mut out = Vec::new();
    for (k, &r) in block_rows.iter().enumerate() {
        let Some(Row { owner: Owner::JointFriction { joint, dof: 2 }, .. }) = rows.get(r) else { continue };
        let place = |dof: usize| {
            let its = |&r: &usize| rows.get(r).is_some_and(|o| o.owner == Owner::JointFriction { joint: *joint, dof });
            block_rows.iter().position(its)
        };
        let slides = |r: usize| {
            let row = block_rows.get(r).and_then(|&r| rows.get(r));
            matches!(row, Some(Row { kind: Kind::Bounded { slid: Slid::Now, .. }, .. }))
        };
        if let (Some(i), Some(j), Some(most)) = (place(0), place(1), most(*joint)) {
            let half = !relaxing && [i, j, k].into_iter().any(slides);
            out.push(Ball { rows: [i, j, k], most: if half { 0.5 * most } else { most }, half });
        }
    }
    out
}

/// The block's impulses by `solve` (its impulses for its rows' terms), each ball's friction within its sphere; `residual` gives
/// the rates that impulses leave, where they can be told, and `diag` the rows' own diagonals.
pub(super) fn solve(
    terms: &[Terms],
    balls: &[Ball],
    (residual, diag): (impl Fn(&[f64]) -> Option<Vec<f64>>, &[f64]),
    mut solve: impl FnMut(&[Terms]) -> Vec<f64>,
) -> Vec<f64> {
    if balls.is_empty() {
        return solve(terms);
    }
    let at = |v: &[f64], k: usize| v.get(k).copied().unwrap_or(0.0);
    let of = |v: &[f64], b: &Ball| b.rows.map(|k| at(v, k));
    let mut trial = terms.to_vec();
    let bound = |trial: &mut [Terms], b: &Ball, lo: [f64; 3], hi: [f64; 3]| {
        for ((&k, lo), hi) in b.rows.iter().zip(lo).zip(hi) {
            if let Some(t) = trial.get_mut(k) {
                (t.lo, t.hi) = (lo, hi);
            }
        }
    };
    for b in balls {
        bound(&mut trial, b, [f64::NEG_INFINITY; 3], [f64::INFINITY; 3]);
    }
    let mut x = solve(&trial);
    // Those that slide, and what each pushes with.
    let mut force: Vec<Option<[f64; 3]>> = balls.iter().map(|b| returned(of(&x, b), b.most)).collect();
    let (mut share, mut last) = (1.0, f64::INFINITY);
    for _ in 0..STEPS {
        if force.iter().all(Option::is_none) {
            return x;
        }
        for (b, f) in balls.iter().zip(&force) {
            if let Some(f) = f {
                bound(&mut trial, b, *f, *f);
            }
        }
        x = solve(&trial);
        let Some(w) = residual(&x) else { return x };
        let mut moved = 0.0_f64;
        for (b, f) in balls.iter().zip(force.iter_mut()) {
            let Some(now) = *f else {
                // Another's slide may set one free that stuck.
                *f = returned(of(&x, b), b.most);
                moved = if f.is_some() { f64::INFINITY } else { moved };
                continue;
            };
            let stiff = of(diag, b).into_iter().fold(0.0, kn_math::det::max);
            if stiff <= 0.0 || b.most <= 0.0 {
                continue;
            }
            let slip = of(&w, b);
            let step = core::array::from_fn(|i| at(&now, i) - share * at(&slip, i) / stiff);
            let next = returned(step, b.most).unwrap_or(step);
            let far = length(core::array::from_fn(|i| at(&next, i) - at(&now, i)));
            moved = kn_math::det::max(moved, far / b.most);
            *f = Some(next);
        }
        if moved <= SETTLED {
            return x;
        }
        if moved > last {
            share *= 0.5;
        }
        last = moved;
    }
    x
}

/// Gives each ball's rows the bounds that its answer `x` leaves them: at them where it slides, and where it sticks, as far as
/// the others leave each room.
pub(super) fn keep(rows: &mut [Row], block_rows: &[usize], balls: &[Ball], x: &[f64]) {
    for b in balls {
        let push = b.rows.map(|k| x.get(k).copied().unwrap_or(0.0));
        let slides = length(push) >= b.most * (1.0 - 1e-9);
        for (&k, push) in b.rows.iter().zip(push) {
            let others = length(b.rows.map(|o| if o == k { 0.0 } else { x.get(o).copied().unwrap_or(0.0) }));
            let room = || kn_math::det::sqrt(kn_math::det::max(b.most * b.most - others * others, 0.0));
            let to = if slides { push.abs() } else { room() };
            if let Some(Kind::Bounded { max, .. }) =
                block_rows.get(k).and_then(|&r| rows.get_mut(r)).map(|r| &mut r.kind)
            {
                *max = if b.half { 2.0 * to } else { to };
            }
        }
    }
}

/// `f` drawn in onto the sphere of radius `most`, if it is outside it.
fn returned(f: [f64; 3], most: f64) -> Option<[f64; 3]> {
    let far = length(f);
    (far > most).then(|| f.map(|v| v * (most / far)))
}

fn length([a, b, c]: [f64; 3]) -> f64 {
    kn_math::det::sqrt(a * a + b * b + c * c)
}
