//! A rope slipping over a rim, solved as its two spans tied (`kn-rope`, `capstan.rs`).
//!
//! While the rope slides over the rim, the tight span's impulse is the slack one's plus the friction, `(e^{μθ} − 1)`
//! times the slack span's own impulse. The friction starts from the slack span's last impulse and is found again until it is its answer's
//! (`settled`): taken a solve late, it grew without end wherever `e^{μθ}` passed 2 (`docs/decisions.md` §862). With `x_tight = x_slack + f` the block is solved in the slack span's
//! impulse alone, for the condition both spans share: the rope's whole length between them, `w_slack + w_tight`.
//! Substituting `x = T y + t₀` keeps the block's matrix symmetric, `Tᵀ M T`.
//!
//! Rims next to each other that both slip the same way chain their ties: `x₁ = x₀ + f₀`, `x₂ = x₁ + f₁`, so
//! `x₂ = x₀ + f₀ + f₁`, every span of the chain following its first, the rope's length over all of them held.

use kn_rope::Grip;

use super::kept::Kept;
use super::{Block, Terms, active_set};
use crate::part::Part;
use crate::rows::{Kind, Owner, Row};

/// Two of a block's rows tied: `x[tight] = x[slack] + offset`.
#[derive(Clone, Copy, Debug)]
pub(super) struct Tie {
    pub(super) slack: usize,
    pub(super) tight: usize,
    pub(super) offset: f64,
    /// `e^{μθ} − 1`.
    pub(super) rubs: f64,
}

/// A tied solve's answer: each row's impulse, and whether the unknown its chain is solved in ended free (the rope
/// held its length, so the split of its residual between the spans is rope sliding) rather than at a bound.
pub(super) struct Tied {
    pub(super) x: Vec<f64>,
    pub(super) free: Vec<bool>,
}

impl Part<'_> {
    /// The ties in a block: each pair of its rows that are the two spans of a rim their rope slips over.
    pub(super) fn ties(&self, rows: &[Row], block: &Block, previous: &[f64]) -> Vec<Tie> {
        let mut out: Vec<Tie> = Vec::new();
        let rope_of = |k: usize| match rows.get(*block.rows.get(k)?)?.owner {
            Owner::Rope { rope, segment } => Some((rope, segment)),
            _ => None,
        };
        for a in 0..block.rows.len() {
            let Some((rope, before)) = rope_of(a) else { continue };
            // The rim the span ends on, the next the rope lies on (`kn-rope`, `leave.rs`), and the span leaving it.
            let Some((rim, node)) =
                self.ropes.get(rope).and_then(|r| r.next_on(before).and_then(|i| Some((i, r.nodes.get(i)?))))
            else {
                continue;
            };
            if node.slip == 0 || !matches!(node.grip, Grip::Slides { .. }) {
                continue;
            }
            let Some(b) = (0..block.rows.len()).find(|&b| rope_of(b) == Some((rope, rim))) else { continue };
            let (slack, tight) = if node.slip > 0 { (a, b) } else { (b, a) };
            // A span both its rims slip towards (tight in two ties) follows the first; the second rim holds for this
            // substep, its slide unrecorded, so it stops slipping and is tested again from its tensions.
            if out.iter().any(|t| t.tight == tight) {
                continue;
            }
            let rubs = node.ratio - 1.0;
            let offset = rubs * previous.get(slack).copied().unwrap_or(0.0);
            out.push(Tie { slack, tight, offset, rubs });
        }
        out
    }

    /// Gives the spans of `ties` their own equations back where the projection moved them (`Part::rope_reached`'s pull, a
    /// fixed impulse): a rope that slides carries what its two spans share, and with each one's pull fixed there was nothing
    /// left to slide. A winch in a machine with a stop or a loop paid out all its rope before its head's sheave, and the
    /// load stayed where it was.
    pub(super) fn free_ties(&mut self, rows: &[Row], block: &Block, (ties, terms): (&[Tie], &mut [Terms]), h: f64) {
        for k in ties.iter().flat_map(|t| [t.slack, t.tight]) {
            let Some(mut row) = block.rows.get(k).and_then(|&i| rows.get(i)).copied() else { continue };
            if let Kind::Rope { reached: reached @ Some(_), .. } = &mut row.kind {
                *reached = None;
                let own = self.terms(&row, h, true);
                if let Some(t) = terms.get_mut(k) {
                    *t = own;
                }
            }
        }
    }
}

/// Each row's root, the row its chain of ties starts from (itself when it is tight in none), and its offset from it:
/// the friction of every tie along the way.
fn roots(n: usize, ties: &[Tie]) -> Vec<(usize, f64)> {
    (0..n)
        .map(|i| {
            let (mut at, mut offset) = (i, 0.0);
            // A chain is at most one tie a row long (`ties` makes no cycle).
            for _ in 0..n {
                let Some(t) = ties.iter().find(|t| t.tight == at) else { break };
                offset += t.offset;
                at = t.slack;
            }
            (at, offset)
        })
        .collect()
}

/// The residual each row's own condition is left with, `w = base + M x`.
fn residual(m: &[f64], base: &[f64], x: &[f64], i: usize) -> f64 {
    let n = x.len();
    base.get(i).copied().unwrap_or(0.0)
        + (0..n).map(|k| m.get(i * n + k).copied().unwrap_or(0.0) * x.get(k).copied().unwrap_or(0.0)).sum::<f64>()
}

/// Records on each tie's tight row the rate the rope slides into it over their rim: all that the rows from it on
/// along its ties (the tight row and every row that follows it, a subtree of the ties) are left short of their own
/// conditions, `−Σ w`. Each row is tight in at most one tie, so each rim's slide has a row of its own, where a span
/// slack to the rims at both its ends would have two. With the chain's unknown at a bound the rope is slack and
/// nothing slides.
pub(super) fn record_slides(rows: &mut [Row], block: &Block, (m, base): (&[f64], &[f64]), tied: &Tied, ties: &[Tie]) {
    let n = tied.x.len();
    // Each row's residual, added to every tight row on its way to its chain's first row.
    let mut into = vec![0.0; n];
    for r in 0..n {
        if !tied.free.get(r).copied().unwrap_or(false) {
            continue;
        }
        let w = residual(m, base, &tied.x, r);
        let mut at = r;
        for _ in 0..=ties.len() {
            let Some(t) = ties.iter().find(|t| t.tight == at) else { break };
            if let Some(slot) = into.get_mut(at) {
                *slot -= w;
            }
            at = t.slack;
        }
    }
    for t in ties {
        let slide = into.get(t.tight).copied().unwrap_or(0.0);
        if let Some(Row { kind: Kind::Rope { slide: s, .. }, .. }) =
            block.rows.get(t.tight).and_then(|&i| rows.get_mut(i))
        {
            *s = slide;
        }
    }
}

/// The most solves for the ties' friction, and how near it has to come, as a share of itself.
const SOLVES: usize = 12;
const NEAR: f64 = 1e-9;

/// [`tied`], its ties' friction found with it: each `(e^{μθ} − 1)` times its slack span's impulse in the answer. All of a chain's follows from the impulse `y` of its first span, which falls
/// in a straight line with the friction given to its chain until a row meets a bound, so a secant on each chain's `y` finds it in three solves. (On each tie by itself it overshot:
/// two bars in a chain each took up the whole of what they were short of together, and threw a 104 kg load at 570 m/s, fuzz seed 1000005436.) One that does not settle answers with the nearest it came.
pub(super) fn settled(
    m: &[f64],
    base: &[f64],
    terms: (&[Terms], &[f64]),
    start: &[f64],
    n: usize,
    ties: &mut [Tie],
) -> Tied {
    // Each tie's chain, by its first row, and its friction over that row's impulse.
    let shares: Vec<(usize, f64)> = ties
        .iter()
        .map(|t| {
            let (mut at, mut ratio) = (t.slack, 1.0);
            for _ in 0..n {
                let Some(before) = ties.iter().find(|b| b.tight == at) else { break };
                ratio *= 1.0 + before.rubs;
                at = before.slack;
            }
            (at, t.rubs * ratio)
        })
        .collect();
    let mut chains: Vec<usize> = shares.iter().map(|&(first, _)| first).collect();
    chains.sort_unstable();
    chains.dedup();
    // Each chain's first impulse as it is taken, and by how much its answer passed the last one taken.
    let mut taken: Vec<f64> =
        chains.iter().map(|&c| kn_math::det::max(start.get(c).copied().unwrap_or(0.0), 0.0)).collect();
    let mut last: Vec<Option<(f64, f64)>> = vec![None; chains.len()];
    let mut best: Option<(f64, Tied)> = None;
    for _ in 0..SOLVES {
        for (tie, &(first, share)) in ties.iter_mut().zip(&shares) {
            let y = chains.iter().position(|&c| c == first).and_then(|c| taken.get(c)).copied().unwrap_or(0.0);
            tie.offset = share * y;
        }
        let out = tied(m, base, terms, start, n, ties);
        let mut far = 0.0_f64;
        for ((&chain, y), last) in chains.iter().zip(&mut taken).zip(&mut last) {
            let answer = kn_math::det::max(out.x.get(chain).copied().unwrap_or(0.0), 0.0);
            let over = answer - *y;
            far = kn_math::det::max(far, over.abs() / kn_math::det::max(answer, *y).max(f64::MIN_POSITIVE));
            // The answer falls as more is taken, or stands still: never less than one for one.
            let steepest: f64 = shares.iter().filter(|s| s.0 == chain).map(|s| s.1).sum();
            let slope = last.map(|(at, was)| (over - was) / (*y - at)).filter(|s| s.is_finite());
            let slope = kn_math::det::min(slope.unwrap_or(-1.0 - steepest), -1.0);
            *last = Some((*y, over));
            *y = kn_math::det::max(*y - over / slope, 0.0);
        }
        let nearer = best.as_ref().is_none_or(|b| far < b.0);
        if nearer {
            best = Some((far, out));
        }
        if far <= NEAR {
            break;
        }
    }
    best.map_or_else(|| tied(m, base, terms, start, n, ties), |b| b.1)
}

/// [`active_set`] with `ties`: the tight rows' impulses follow their chain's first row's, which stands for them all
/// in the solve.
pub(super) fn tied(
    m: &[f64],
    base: &[f64],
    (terms, alone): (&[Terms], &[f64]),
    start: &[f64],
    n: usize,
    ties: &[Tie],
) -> Tied {
    let root = roots(n, ties);
    // The kept unknowns (each chain's first row), and for each row the kept unknown it follows and its offset.
    let kept: Vec<usize> = (0..n).filter(|&i| root.get(i).is_some_and(|&(r, _)| r == i)).collect();
    let f = kept.len();
    let mut slot = vec![0; n];
    for (k, &i) in kept.iter().enumerate() {
        if let Some(s) = slot.get_mut(i) {
            *s = k;
        }
    }
    let col = |i: usize| {
        let (r, offset) = root.get(i).copied().unwrap_or((i, 0.0));
        (slot.get(r).copied().unwrap_or(0), offset)
    };
    // M' = Tᵀ M T, base' = Tᵀ (base + M t₀).
    let mut m2 = vec![0.0; f * f];
    let mut base2 = vec![0.0; f];
    for i in 0..n {
        let (ri, _) = col(i);
        let shifted: f64 = base.get(i).copied().unwrap_or(0.0)
            + (0..n).map(|k| m.get(i * n + k).copied().unwrap_or(0.0) * col(k).1).sum::<f64>();
        if let Some(s) = base2.get_mut(ri) {
            *s += shifted;
        }
        for k in 0..n {
            if let Some(s) = m2.get_mut(ri * f + col(k).0) {
                *s += m.get(i * n + k).copied().unwrap_or(0.0);
            }
        }
    }
    // Each kept unknown's bounds keep every row that follows it within its own: `lo ≤ y + offset ≤ hi`.
    let mut terms2: Vec<Terms> =
        kept.iter().map(|&i| terms.get(i).copied().unwrap_or(Terms { r: 0.0, lo: 0.0, hi: 0.0, soft: 0.0 })).collect();
    let mut alone2 = vec![0.0; f];
    for i in 0..n {
        let (k, offset) = col(i);
        let t = terms.get(i).copied().unwrap_or(Terms { r: 0.0, lo: 0.0, hi: 0.0, soft: 0.0 });
        if let Some(t2) = terms2.get_mut(k) {
            t2.lo = kn_math::det::max(t2.lo, t.lo - offset);
            t2.hi = kn_math::det::min(t2.hi, t.hi - offset);
        }
        if let Some(a) = alone2.get_mut(k) {
            *a += alone.get(i).copied().unwrap_or(0.0);
        }
    }
    let start2: Vec<f64> = kept.iter().map(|&i| start.get(i).copied().unwrap_or(0.0)).collect();
    let y = active_set(&m2, &base2, (&terms2, &alone2), (&start2, &mut Kept::default()), f);
    let x = (0..n)
        .map(|i| {
            let (k, offset) = col(i);
            y.get(k).copied().unwrap_or(0.0) + offset
        })
        .collect();
    let free = (0..n)
        .map(|i| {
            let k = col(i).0;
            match (y.get(k), terms2.get(k)) {
                (Some(&yk), Some(t)) => yk > t.lo && yk < t.hi,
                _ => false,
            }
        })
        .collect();
    Tied { x, free }
}

#[cfg(test)]
mod tests;
