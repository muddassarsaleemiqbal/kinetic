//! The screen: each beam's utilisation bounded from its modes' before its load is found, and only the beams whose
//! bound could reach the largest so far, or ultimate, found.

use super::table::{Coefficients, Influence, combine};

/// How near the decision a utilisation may come before the direct solve decides it: a relative and an absolute
/// padding on every bound, and the band about 1 (ultimate), `GUARD` times the beam's bound where that passes 1, and
/// between the two largest overloads that is left to the direct solve. The table and the direct solve each give the loads to rounding; on the frames tested they agree to
/// 5e-9 of the largest load after breaks and to 5e-10 before (`tests.rs`), so a decision more than this from its
/// threshold is the same either way. The bound's own rounding, about 50 modes' sums, is some 1e-14.
pub const GUARD: f64 = 1e-8;

/// Beams a tile holds: its bound for each mode is the largest of theirs.
pub(super) const TILE: usize = 16;

/// A check's answer.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Check {
    /// The largest utilisation of any beam (its von Mises stress over its ultimate strength).
    pub peak: f64,
    /// The beams at or past ultimate, in the frame's order.
    pub past: Vec<usize>,
    /// The beams whose loads were found (the rest were bounded below the decision).
    pub found: usize,
}

/// A check by the table, or a case too near a decision for it.
#[derive(Clone, Debug, PartialEq)]
pub enum Verdict {
    /// The table's answer.
    Screened(Check),
    /// A utilisation within [`GUARD`] of ultimate, or two largest overloads within twice it of each other: the
    /// direct solve decides.
    Ambiguous,
}

/// `Σ |cⱼ| bⱼ`, padded by [`GUARD`]: a bound on the utilisation of any beam whose modes' utilisations are at most
/// `b` (see the module documentation). `abs` holds `|cⱼ|`.
pub(super) fn bound(b: &[f64], abs: &[f64]) -> f64 {
    let mut lanes = [0.0; 6];
    for (bs, cs) in b.as_chunks::<6>().0.iter().zip(abs.as_chunks::<6>().0) {
        for ((lane, &x), &y) in lanes.iter_mut().zip(bs).zip(cs) {
            *lane += x * y;
        }
    }
    lanes.iter().sum::<f64>() * (1.0 + GUARD) + GUARD
}

impl Influence {
    /// The largest utilisation and the beams past ultimate for coefficients `c`, beams bounded below both found
    /// skipped.
    #[must_use]
    pub fn check(&self, c: &Coefficients) -> Verdict {
        let modes = self.modes.max(1);
        let abs: Vec<f64> = c.0.iter().map(|v| v.abs()).collect();
        let mut out = Check::default();
        let mut second = 0.0_f64;
        for (chunk, tile) in self.order.chunks(TILE).zip(self.tiles.chunks_exact(modes)) {
            if bound(tile, &abs) < kn_math::det::min(out.peak, 1.0) {
                continue;
            }
            for &b in chunk {
                let (Some(bounds), Some(row), Some(m)) = (
                    self.bounds.get(b * modes..(b + 1) * modes),
                    self.rows.get(b * modes..(b + 1) * modes),
                    self.members.get(b),
                ) else {
                    continue;
                };
                if bound(bounds, &abs) < kn_math::det::min(out.peak, 1.0) {
                    continue;
                }
                out.found += 1;
                let u = m.section.stress(&combine(row, &c.0), &m.material).utilisation;
                // The band scales with the beam's bound, `Σ |cⱼ| U(Rⱼ)`: the table's error and `combine`'s rounding
                // are relative to the loads its modes carry, not to its own (the round 18 review, finding 5).
                if (u - 1.0).abs() <= GUARD * kn_math::det::max(1.0, bound(bounds, &abs)) {
                    return Verdict::Ambiguous;
                }
                second = kn_math::det::max(second, kn_math::det::min(out.peak, u));
                out.peak = kn_math::det::max(out.peak, u);
                if u >= 1.0 {
                    out.past.push(b);
                }
            }
        }
        if out.past.len() > 1 && out.peak - second <= 2.0 * GUARD {
            return Verdict::Ambiguous;
        }
        out.past.sort_unstable();
        Verdict::Screened(out)
    }
}
