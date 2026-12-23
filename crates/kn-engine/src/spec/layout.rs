//! Layout and firing phases (`machines-engines.md` §2.1): each cylinder's firing TDC, its bank's axis, its crank
//! throw and its place along the crank.
//!
//! A cylinder is at TDC when its throw lines up with its bank's axis, `θ + ψ_k = β_k`; it fires at the TDC where
//! `θ = φ_k`, so the throw is `ψ_k = β_k − φ_k`. The firing phases come from a real firing order where one is
//! standard (Heywood 2018, §2.2 and Table 2.1; Taylor 1985, vol. 2, ch. 8): inline 3 `1-3-2`, 4 `1-3-4-2`, 5
//! `1-2-4-5-3`, 6 `1-5-3-6-2-4`, 8 `1-6-2-5-8-3-7-4`; the 90° cross-plane V8 `1-8-4-3-6-5-7-2` (odd cylinders on the
//! left bank); the 60° V12 with each bank an inline six on `1-5-3-6-2-4` and each right cylinder firing 300° after
//! its left partner on the shared throw (1–6 left: `1-8-5-10-3-7-6-11-2-9-4-12`). A V-twin shares one throw and so fires odd, at
//! `0` and `360° + β`. Other counts fire evenly in cylinder order, the left and right banks taking turns.
//!
//! **A radial** has every cylinder of a row on one throw, an odd count of them so that every second one fires as the crank goes round:
//! `1-3-5-7-9-2-4-6-8` for nine. A second row stands between the first's cylinders, its throw across from the first's, and fires in the
//! first's gaps. Its rods hang on one master rod, whose small extra swing is left out: each piston moves here as if it had its own.
//!
//! Cylinders are numbered here left bank first (`1..m`), then right (`m+1..2m`), each bank from the front; the
//! firing orders above are rewritten into this numbering.

use core::f64::consts::PI;

use super::{Cycle, SpecError};

/// How the cylinders are arranged.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Layout {
    /// One bank, upright.
    Inline,
    /// Two banks at the given included angle, rad, sharing throws pairwise.
    Vee(f64),
    /// Two opposed banks (a boxer): a vee of 180°.
    Flat,
    /// A star of cylinders round one throw, in as many rows one behind the other as this, each with an odd count.
    Radial(u8),
}

/// One cylinder's place and phase.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cylinder {
    /// The crank angle of this cylinder's firing TDC, rad, in `[0, cycle angle)`.
    pub fire: f64,
    /// The bank's axis from vertical, rad, positive to the left.
    pub bank: f64,
    /// The throw's angle at crank angle zero, rad, in `[0, 2π)`.
    pub throw: f64,
    /// Place along the crank from its middle, in bore spacings.
    pub axial: f64,
}

/// Wraps `x` into `[0, period)`.
fn wrap(x: f64, period: f64) -> f64 {
    let y = x % period;
    if y < 0.0 { y + period } else { y }
}

/// A standard firing order for `n` cylinders of `layout`, in this module's numbering (1-based), or `None`.
fn standard_order(layout: Layout, n: usize) -> Option<&'static [usize]> {
    match (layout, n) {
        (Layout::Inline, 3) => Some(&[1, 3, 2]),
        (Layout::Inline, 4) => Some(&[1, 3, 4, 2]),
        (Layout::Inline, 5) => Some(&[1, 2, 4, 5, 3]),
        (Layout::Inline, 6) => Some(&[1, 5, 3, 6, 2, 4]),
        (Layout::Inline, 8) => Some(&[1, 6, 2, 5, 8, 3, 7, 4]),
        // GM 1-8-4-3-6-5-7-2 with odd cylinders left: GM 2k−1 → k, GM 2k → 4 + k.
        (Layout::Vee(_), 8) => Some(&[1, 8, 6, 2, 7, 3, 4, 5]),
        (Layout::Vee(_), 12) => Some(&[1, 8, 5, 10, 3, 7, 6, 11, 2, 9, 4, 12]),
        (Layout::Vee(_), 6) => Some(&[1, 4, 2, 5, 3, 6]),
        _ => None,
    }
}

/// A radial's `n` cylinders in `rows`, one or two, numbered round the front row and then round the next.
fn radial(n: usize, rows: usize, cycle: Cycle) -> Result<Vec<Cylinder>, SpecError> {
    let count = |n: usize| u32::try_from(n).map(f64::from).map_err(|_| SpecError::Cylinders);
    if n == 0 || !(1..=2).contains(&rows) || !n.is_multiple_of(rows) || (n / rows).is_multiple_of(2) || n / rows < 3 {
        return Err(SpecError::Cylinders);
    }
    let (each, total) = (n / rows, count(n)?);
    let (between, period) = (2.0 * PI / count(each)?, cycle.angle());
    (0..n)
        .map(|k| {
            let (row, place) = (count(k / each)?, count(k % each)?);
            // The next row stands in this one's gaps, on a throw across from it.
            let bank = between * (place + 0.5 * row);
            let throw = wrap(PI * row, 2.0 * PI);
            // It comes to its top once a turn, and fires at that of the two that falls on the beat.
            let top = wrap(bank - throw, 2.0 * PI);
            let beat = period / total;
            let off = |phase: f64| ((phase / beat - row) / count(rows).unwrap_or(1.0)).fract().abs();
            let on = |phase: f64| off(phase) < 1e-6 || off(phase) > 1.0 - 1e-6;
            let fire = if on(top) || top + 2.0 * PI >= period - 1e-9 { top } else { top + 2.0 * PI };
            Ok(Cylinder { fire, bank, throw, axial: row - 0.5 * (count(rows)? - 1.0) })
        })
        .collect()
}

/// Every cylinder of an engine of `n` cylinders, `layout` and `cycle`.
///
/// # Errors
/// [`SpecError::Cylinders`] for a count the layout cannot hold (an odd count in two banks, an even one in a radial's row).
pub fn cylinders(layout: Layout, n: usize, cycle: Cycle) -> Result<Vec<Cylinder>, SpecError> {
    if let Layout::Radial(rows) = layout {
        return radial(n, usize::from(rows), cycle);
    }
    let vee = match layout {
        Layout::Inline | Layout::Radial(_) => None,
        Layout::Vee(angle) => Some(angle),
        Layout::Flat => Some(PI),
    };
    if n == 0 || (vee.is_some() && !n.is_multiple_of(2)) {
        return Err(SpecError::Cylinders);
    }
    let period = cycle.angle();
    let count = f64::from(u32::try_from(n).map_err(|_| SpecError::Cylinders)?);
    let interval = period / count;
    let half = n / 2;
    let side = |k: usize| -> (f64, f64) {
        // (bank axis, axial place) of the 0-based cylinder `k`.
        match vee {
            None => (0.0, f64::from(u32::try_from(k).unwrap_or(0)) - 0.5 * (count - 1.0)),
            Some(angle) => {
                let row = if k < half { k } else { k - half };
                let rows = 0.5 * count;
                let place = f64::from(u32::try_from(row).unwrap_or(0)) - 0.5 * (rows - 1.0);
                (if k < half { 0.5 * angle } else { -0.5 * angle }, place)
            }
        }
    };
    let mut fire = vec![0.0; n];
    if let (Some(angle), 2, Cycle::FourStroke) = (vee, n, cycle) {
        // A V-twin on one throw: the second fires when the shared throw reaches its own bank, one turn later.
        if let Some(f) = fire.get_mut(1) {
            *f = wrap(2.0 * PI - angle, period);
        }
    } else {
        let order: Vec<usize> = standard_order(layout, n).map_or_else(
            || {
                (0..n)
                    .map(|j| match vee {
                        // Alternate the banks: L1 R1 L2 R2 ...
                        Some(_) => {
                            if j.is_multiple_of(2) {
                                j / 2 + 1
                            } else {
                                half + j / 2 + 1
                            }
                        }
                        None => j + 1,
                    })
                    .collect()
            },
            <[usize]>::to_vec,
        );
        for (j, &cyl) in order.iter().enumerate() {
            let slot = fire.get_mut(cyl.wrapping_sub(1)).ok_or(SpecError::Cylinders)?;
            *slot = f64::from(u32::try_from(j).map_err(|_| SpecError::Cylinders)?) * interval;
        }
    }
    Ok(fire
        .iter()
        .enumerate()
        .map(|(k, &f)| {
            let (bank, axial) = side(k);
            Cylinder { fire: f, bank, throw: wrap(bank - f, 2.0 * PI), axial }
        })
        .collect())
}
