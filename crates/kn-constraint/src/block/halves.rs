//! A block's matrix over one tree from each row's own half of it.
//!
//! The joint-space impulses `u` that a unit impulse along a row leaves at the joints on its way in to the root, and the
//! impulse `p` it brings a free root, are all that the row's response hangs on: `J_r M⁻¹ J_cᵀ = Σ u_rᵀ D⁻¹ u_c +
//! p_rᵀ I⁻¹ p_c` over the joints both reach (the innovations factorisation `M⁻¹ = (1 − HΨK)ᵀ D⁻¹ (1 − HΨK)`:
//! Rodriguez, Jain and Kreutz-Delgado, "A spatial operator algebra for manipulator modeling and control", *Int. J.
//! Robotics Research* 10(4), 1991). So a row is walked in once, and an entry is the product of two rows' halves, where
//! each column had been walked in to the root and out again over every link, and read at every row. A sum of products
//! with nothing taken away: a row that its joints hold altogether comes out as nothing, not as the rounding of two large
//! numbers (decisions §1356).

use kn_articulation::{Parent, Tree};
use kn_body::Sv;
use kn_math::DVec3;

use super::super::dense::dot;
use super::path::Term;

/// The rows up to which the products cost less than the walks out, whatever the tree.
const ROWS: usize = 128;
/// And the joint coordinates up to which they do, whatever the rows.
const COORDINATES: usize = 96;

/// What a row has brought a link: its impulse there and on its joint's own coordinates, and whether it has any.
#[derive(Clone, Copy, Default)]
struct Brought {
    sp: Sv,
    su: DVec3,
    reached: bool,
}

/// The rows' halves over a span of a tree's links.
pub(super) struct Halves {
    width: usize,
    /// Each row's `u` at every joint of the span and `p` at its free root, and the same by `D⁻¹` and `I⁻¹`.
    halves: Vec<f64>,
    weighed: Vec<f64>,
    /// The coordinates of the free root, the first of them, and the range of the others that each row reaches.
    root: usize,
    reach: Vec<(usize, usize)>,
}

impl Halves {
    /// The halves of the rows `of` (a row's terms), `n` of them, over `span` of `t`; `place` gives a link's place there. None where
    /// the walks out cost less, and where a joint slides in a bushing (`kn-articulation`, `slide.rs`), whose two parts are
    /// solved one after the other.
    pub(super) fn new<'a>(
        t: &Tree,
        (span, place): (&[usize], impl Fn(usize) -> usize),
        (n, of): (usize, impl Fn(usize) -> &'a [Term]),
    ) -> Option<Self> {
        let mut starts = Vec::with_capacity(span.len());
        let mut width = 0;
        for &l in span {
            let link = t.links.get(l).filter(|link| link.slide.is_none())?;
            starts.push(width);
            width += if link.parent == Parent::Free { 6 } else { link.dyn_.n };
        }
        if n > ROWS && width > COORDINATES {
            return None;
        }
        let free = |l: &usize| t.links.get(*l).is_some_and(|link| link.parent == Parent::Free);
        let root = if span.first().is_some_and(free) { 6 } else { 0 };
        let mut out = Self {
            width,
            halves: vec![0.0; n * width],
            weighed: vec![0.0; n * width],
            root,
            reach: Vec::with_capacity(n),
        };
        let mut w = vec![Brought::default(); span.len()];
        let rows = out.halves.chunks_exact_mut(width.max(1)).zip(out.weighed.chunks_exact_mut(width.max(1)));
        for (r, (half, weighed)) in rows.enumerate() {
            w.fill(Brought::default());
            for term in of(r) {
                let (Term::Body(i, _) | Term::Joint(i, _)) = *term;
                let Some(x) = w.get_mut(i) else { continue };
                x.reached = true;
                match *term {
                    Term::Body(_, j) => x.sp -= j,
                    Term::Joint(_, j) => x.su += j,
                }
            }
            let mut reach = (width, root);
            // Leaves first.
            for ((i, &l), &start) in span.iter().enumerate().zip(&starts).rev() {
                let (Some(link), Some(x)) = (t.links.get(l), w.get(i).copied().filter(|x| x.reached)) else { continue };
                let dy = &link.dyn_;
                if link.parent == Parent::Free {
                    let moved = t.root_ia_inv.mul_motion(x.sp);
                    for (to, v) in [(&mut *half, x.sp), (&mut *weighed, moved)] {
                        put(to, start, &v.ang.to_array());
                        put(to, start + 3, &v.lin.to_array());
                    }
                    continue;
                }
                let su = x.su - dy.s_onto(x.sp);
                let q = dy.d_solve(su);
                reach = (reach.0.min(start), reach.1.max(start + dy.n));
                put(half, start, su.to_array().get(..dy.n).unwrap_or(&[]));
                put(weighed, start, q.to_array().get(..dy.n).unwrap_or(&[]));
                let Parent::Link(p) = link.parent else { continue };
                let up = if dy.n == 0 { x.sp } else { x.sp + dy.u_mul(q) };
                let shift = t.links.get(p).map_or(DVec3::ZERO, |q| dy.at - q.dyn_.at);
                if let Some(parent) = w.get_mut(place(p)) {
                    parent.sp += up.shift_force(shift);
                    parent.reached = true;
                }
            }
            out.reach.push(reach);
        }
        Some(out)
    }

    /// Adds the matrix's columns from `from` on into `a`, `n` wide: each entry by the later of its two rows' half, so that it is
    /// the same on both sides of the diagonal.
    pub(super) fn add(&self, a: &mut [f64], n: usize, from: usize) {
        let mut put = |r: usize, c: usize, v: f64| {
            if let Some(slot) = a.get_mut(r * n + c).filter(|_| c >= from) {
                *slot += v;
            }
        };
        for r in from..n {
            for c in 0..=r {
                let v = self.entry(r, c);
                put(r, c, v);
                if c != r {
                    put(c, r, v);
                }
            }
        }
    }

    /// How fast a unit impulse along row `c` moves row `r` along itself.
    fn entry(&self, r: usize, c: usize) -> f64 {
        let half = self.halves.get(r * self.width..(r + 1) * self.width).unwrap_or(&[]);
        let weighed = self.weighed.get(c * self.width..(c + 1) * self.width).unwrap_or(&[]);
        let part = |from: usize, to: usize| match (half.get(from..to), weighed.get(from..to)) {
            (Some(half), Some(weighed)) => dot(half, weighed),
            _ => 0.0,
        };
        // Both reach the root, and beyond it what their ranges share: two limbs share nothing.
        let ((a, b), (c, d)) = match (self.reach.get(r), self.reach.get(c)) {
            (Some(r), Some(c)) => (*r, *c),
            _ => return 0.0,
        };
        let (from, to) = (a.max(c), b.min(d));
        part(0, self.root) + if from < to { part(from, to) } else { 0.0 }
    }
}

/// Writes `values` into `to` from `start` on.
fn put(to: &mut [f64], start: usize, values: &[f64]) {
    for (slot, v) in to.iter_mut().skip(start).zip(values) {
        *slot = *v;
    }
}
