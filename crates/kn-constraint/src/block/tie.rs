//! A rope slipping over a rim, solved as its two spans tied (`kn-rope`, `capstan.rs`).
//!
//! While the rope slides over the rim, the tight span's impulse is the slack one's plus the friction, `(e^{μθ} − 1)`
//! times the slack span's impulse of the last substep: the friction is taken from the tension a substep before, an
//! explicit friction force. With `x_tight = x_slack + f` the block is solved in the slack span's
//! impulse alone, for the condition both spans share: the rope's whole length between them, `w_slack + w_tight`.
//! Substituting `x = T y + t₀` keeps the block's matrix symmetric, `Tᵀ M T`.

use kn_rope::Grip;

use super::{Block, Terms, active_set};
use crate::part::Part;
use crate::rows::{Kind, Owner, Row};

/// Two of a block's rows tied: `x[tight] = x[slack] + offset`.
#[derive(Clone, Copy, Debug)]
pub(super) struct Tie {
    slack: usize,
    tight: usize,
    offset: f64,
}

impl Part<'_> {
    /// The ties in a block: each pair of its rows that are the two spans of a rim their rope slips over.
    pub(super) fn ties(&self, rows: &[Row], block: &Block, previous: &[f64]) -> Vec<Tie> {
        let mut out = Vec::new();
        let rope_of = |k: usize| match rows.get(*block.rows.get(k)?)?.owner {
            Owner::Rope { rope, segment } => Some((rope, segment)),
            _ => None,
        };
        for a in 0..block.rows.len() {
            let Some((rope, before)) = rope_of(a) else { continue };
            let Some(node) = self.ropes.get(rope).and_then(|r| r.nodes.get(before + 1)) else { continue };
            if node.slip == 0 || !matches!(node.grip, Grip::Slides { .. }) {
                continue;
            }
            let Some(b) = (0..block.rows.len()).find(|&b| rope_of(b) == Some((rope, before + 1))) else { continue };
            let (slack, tight) = if node.slip > 0 { (a, b) } else { (b, a) };
            let offset = (node.ratio - 1.0) * previous.get(slack).copied().unwrap_or(0.0);
            out.push(Tie { slack, tight, offset });
        }
        out
    }
}

/// Records on each tie's slack row the rate the rope slides out of it: the residual its own condition is left with,
/// `w = base + M x`, which the slide makes up (the slack span loses free length at that rate, the tight one gains it).
pub(super) fn record_slides(rows: &mut [Row], block: &Block, (m, base, x): (&[f64], &[f64], &[f64]), ties: &[Tie]) {
    let n = block.rows.len();
    for t in ties {
        let w = base.get(t.slack).copied().unwrap_or(0.0)
            + (0..n)
                .map(|k| m.get(t.slack * n + k).copied().unwrap_or(0.0) * x.get(k).copied().unwrap_or(0.0))
                .sum::<f64>();
        if let Some(Row { kind: Kind::Rope { slide, .. }, .. }) = block.rows.get(t.slack).and_then(|&i| rows.get_mut(i))
        {
            *slide = w;
        }
    }
}

/// [`active_set`] with `ties`: the tight rows' impulses follow their slack rows', and each slack row stands for
/// both in the solve.
pub(super) fn tied(
    m: &[f64],
    base: &[f64],
    (terms, alone): (&[Terms], &[f64]),
    start: &[f64],
    n: usize,
    ties: &[Tie],
) -> Vec<f64> {
    // The kept unknowns, and for each row the kept unknown it follows and its offset.
    let kept: Vec<usize> = (0..n).filter(|&i| ties.iter().all(|t| t.tight != i)).collect();
    let f = kept.len();
    let follow: Vec<(usize, f64)> = (0..n)
        .map(|i| {
            let (of, offset) = ties.iter().find(|t| t.tight == i).map_or((i, 0.0), |t| (t.slack, t.offset));
            (kept.iter().position(|&k| k == of).unwrap_or(0), offset)
        })
        .collect();
    let col = |i: usize| follow.get(i).copied().unwrap_or((0, 0.0));
    // M' = Tᵀ M T, base' = Tᵀ (base + M t₀).
    let mut m2 = vec![0.0; f * f];
    let mut base2 = vec![0.0; f];
    for i in 0..n {
        let (ri, _) = col(i);
        let shifted: f64 = base.get(i).copied().unwrap_or(0.0)
            + (0..n).map(|k| m.get(i * n + k).copied().unwrap_or(0.0) * col(k).1).sum::<f64>();
        if let Some(slot) = base2.get_mut(ri) {
            *slot += shifted;
        }
        for k in 0..n {
            if let Some(slot) = m2.get_mut(ri * f + col(k).0) {
                *slot += m.get(i * n + k).copied().unwrap_or(0.0);
            }
        }
    }
    // A slack row's bound keeps its tight row's impulse from going below zero too.
    let terms2: Vec<Terms> = kept
        .iter()
        .map(|&i| {
            let mut t = terms.get(i).copied().unwrap_or(Terms { r: 0.0, lo: 0.0, hi: 0.0, soft: 0.0 });
            for tie in ties.iter().filter(|tie| tie.slack == i) {
                t.lo = kn_math::det::max(t.lo, -tie.offset);
            }
            t
        })
        .collect();
    let alone2: Vec<f64> = kept
        .iter()
        .map(|&i| {
            alone.get(i).copied().unwrap_or(0.0)
                + ties.iter().filter(|t| t.slack == i).map(|t| alone.get(t.tight).copied().unwrap_or(0.0)).sum::<f64>()
        })
        .collect();
    let start2: Vec<f64> = kept.iter().map(|&i| start.get(i).copied().unwrap_or(0.0)).collect();
    let y = active_set(&m2, &base2, (&terms2, &alone2), &start2, f);
    (0..n)
        .map(|i| {
            let (k, offset) = col(i);
            y.get(k).copied().unwrap_or(0.0) + offset
        })
        .collect()
}
