//! The screen: each beam's utilisation bounded from its modes' before its load is found, and only the beams whose
//! bound could reach the largest so far, or ultimate, found.

use super::table::{Coefficients, Influence};
use crate::JointLoad;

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
    /// skipped. Uses the SoA tile-bounds layout and skips zero modes to avoid reading untouched cache lines.
    #[must_use]
    pub fn check(&self, c: &Coefficients) -> Verdict {
        let modes = self.modes.max(1);
        let mut nz: Vec<(usize, f64, f64)> = Vec::with_capacity(c.0.len());
        for (m, &v) in c.0.iter().enumerate() {
            if v != 0.0 {
                nz.push((m, v, v.abs()));
            }
        }
        let mut out = Check::default();
        let mut second = 0.0_f64;
        for (ti, (chunk, tile)) in self.order.chunks(TILE).zip(self.tiles.chunks_exact(modes)).enumerate() {
            let mut tile_sum = 0.0_f64;
            for &(m, _, a) in &nz {
                tile_sum += a * tile.get(m).copied().unwrap_or(0.0);
            }
            let thresh = kn_math::det::min(out.peak, 1.0);
            if tile_sum * (1.0 + GUARD) + GUARD < thresh {
                continue;
            }
            let mut beam_sum = [0.0_f64; TILE];
            let tb_base = ti * modes * TILE;
            for &(m, _, a) in &nz {
                let Some(slice) = self.tile_bounds.get(tb_base + m * TILE..tb_base + (m + 1) * TILE) else {
                    continue;
                };
                for (acc, &v) in beam_sum.iter_mut().zip(slice) {
                    *acc += a * v;
                }
            }
            let base_pos = ti * TILE;
            for (slot, &b) in chunk.iter().enumerate() {
                let bnd = beam_sum.get(slot).copied().unwrap_or(0.0) * (1.0 + GUARD) + GUARD;
                if bnd < kn_math::det::min(out.peak, 1.0) {
                    continue;
                }
                let pos = base_pos + slot;
                let (Some(row), Some(m)) =
                    (self.ordered_rows.get(pos * modes..(pos + 1) * modes), self.ordered_members.get(pos))
                else {
                    continue;
                };
                out.found += 1;
                let mut load = JointLoad::default();
                for &(mi, k, _) in &nz {
                    if let Some(r) = row.get(mi) {
                        load.force += r.force * k;
                        load.moment += r.moment * k;
                    }
                }
                let u = m.section.stress(&load, &m.material).utilisation;
                // The band scales with the beam's bound, `Σ |cⱼ| U(Rⱼ)`: the table's error and `combine`'s rounding
                // are relative to the loads its modes carry, not to its own (the round 18 review, finding 5).
                if (u - 1.0).abs() <= GUARD * kn_math::det::max(1.0, bnd) {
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

    /// Each active case's per-beam bounds over the tile whose bounds start at `tb_base`, into `beam_sums`.
    fn fill_bounds(
        &self,
        tb_base: usize,
        nz: &[Vec<(usize, f64, f64)>],
        active: &[usize],
        beam_sums: &mut [[f64; TILE]],
    ) {
        for &ci in active {
            let Some(bs) = beam_sums.get_mut(ci) else { continue };
            *bs = [0.0; TILE];
            let Some(nzc) = nz.get(ci) else { continue };
            for &(m, _, a) in nzc {
                let Some(slice) = self.tile_bounds.get(tb_base + m * TILE..tb_base + (m + 1) * TILE) else {
                    continue;
                };
                for (acc, &v) in bs.iter_mut().zip(slice) {
                    *acc += a * v;
                }
            }
        }
    }

    /// Checks a batch of cases against this shared table at once, streaming each tile's bounds and influence rows once
    /// into L1 cache across all passing cases in the batch. Returns the exact same [`Verdict`] per case as [`Self::check`].
    #[must_use]
    pub fn check_many(&self, cases: &[Coefficients]) -> Vec<Verdict> {
        let n = cases.len();
        if n <= 1 {
            return cases.iter().map(|c| self.check(c)).collect();
        }
        let modes = self.modes.max(1);
        let nz: Vec<Vec<(usize, f64, f64)>> = cases
            .iter()
            .map(|c| c.0.iter().enumerate().filter(|&(_, &v)| v != 0.0).map(|(m, &v)| (m, v, v.abs())).collect())
            .collect();
        let mut outs = vec![Check::default(); n];
        let mut seconds = vec![0.0_f64; n];
        let mut ambig = vec![false; n];
        let mut active: Vec<usize> = Vec::with_capacity(n);
        let mut beam_sums: Vec<[f64; TILE]> = vec![[0.0; TILE]; n];
        for (ti, (chunk, tile)) in self.order.chunks(TILE).zip(self.tiles.chunks_exact(modes)).enumerate() {
            tile_active(tile, &nz, &outs, &ambig, &mut active);
            if active.is_empty() {
                continue;
            }
            self.fill_bounds(ti * modes * TILE, &nz, &active, &mut beam_sums);
            let base_pos = ti * TILE;
            for (slot, &b) in chunk.iter().enumerate() {
                let pos = base_pos + slot;
                let (Some(row), Some(m)) =
                    (self.ordered_rows.get(pos * modes..(pos + 1) * modes), self.ordered_members.get(pos))
                else {
                    continue;
                };
                for &ci in &active {
                    if ambig.get(ci).copied().unwrap_or(true) {
                        continue;
                    }
                    let bnd =
                        beam_sums.get(ci).and_then(|bs| bs.get(slot)).copied().unwrap_or(0.0) * (1.0 + GUARD) + GUARD;
                    let Some(out) = outs.get_mut(ci) else { continue };
                    if bnd < kn_math::det::min(out.peak, 1.0) {
                        continue;
                    }
                    out.found += 1;
                    let mut load = JointLoad::default();
                    if let Some(nzc) = nz.get(ci) {
                        for &(mi, k, _) in nzc {
                            if let Some(r) = row.get(mi) {
                                load.force += r.force * k;
                                load.moment += r.moment * k;
                            }
                        }
                    }
                    let u = m.section.stress(&load, &m.material).utilisation;
                    if (u - 1.0).abs() <= GUARD * kn_math::det::max(1.0, bnd) {
                        if let Some(flag) = ambig.get_mut(ci) {
                            *flag = true;
                        }
                        continue;
                    }
                    if let Some(sec) = seconds.get_mut(ci) {
                        *sec = kn_math::det::max(*sec, kn_math::det::min(out.peak, u));
                    }
                    out.peak = kn_math::det::max(out.peak, u);
                    if u >= 1.0 {
                        out.past.push(b);
                    }
                }
            }
        }
        outs.into_iter()
            .zip(seconds)
            .zip(ambig)
            .map(|((mut out, sec), is_ambig)| {
                if is_ambig || (out.past.len() > 1 && out.peak - sec <= 2.0 * GUARD) {
                    Verdict::Ambiguous
                } else {
                    out.past.sort_unstable();
                    Verdict::Screened(out)
                }
            })
            .collect()
    }
}

/// The cases (not yet ambiguous) a tile's bound `Σ |cⱼ| tileⱼ` could still raise past their peak, into `active`.
fn tile_active(tile: &[f64], nz: &[Vec<(usize, f64, f64)>], outs: &[Check], ambig: &[bool], active: &mut Vec<usize>) {
    active.clear();
    for (ci, (nzc, (out, &is_ambig))) in nz.iter().zip(outs.iter().zip(ambig)).enumerate() {
        if is_ambig {
            continue;
        }
        let tile_sum: f64 = nzc.iter().map(|&(m, _, a)| a * tile.get(m).copied().unwrap_or(0.0)).sum();
        if tile_sum * (1.0 + GUARD) + GUARD >= kn_math::det::min(out.peak, 1.0) {
            active.push(ci);
        }
    }
}
