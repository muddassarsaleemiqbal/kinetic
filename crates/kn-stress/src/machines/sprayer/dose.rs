//! What a boom's nozzles lay on the ground they pass: a steady flow each, on strips half a metre wide cut into patches a quarter metre long.

use std::collections::VecDeque;

/// A nozzle's flow, m³/s: an ISO 10625 size 03 tip, 1.2 L/min at 3 bar.
pub(super) const FLOW: f64 = 1.2e-3 / 60.0;
/// A patch's length along the way, m, and how many of them back are still looked at: ten metres.
const PATCH: f64 = 0.25;
const KEPT: usize = 40;
/// How far behind the hindmost nozzle a patch is done with, m.
const DONE: f64 = 1.5;

/// The patches the boom is over and has just passed.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(super) struct Laid {
    /// Where the first open row begins, m along the way, and the seconds of each nozzle on each row from there.
    from: Option<f64>,
    open: VecDeque<Vec<f64>>,
    /// The rows done with, as shares of what they should have had.
    done: VecDeque<Vec<f64>>,
    /// The seconds a patch should have.
    due: f64,
}

impl Laid {
    /// For a machine meant to go at `speed` m/s.
    pub(super) fn new(speed: f64) -> Self {
        Self { due: PATCH / speed, ..Self::default() }
    }

    /// `dt` seconds of each nozzle's flow where it is, `at` along the way.
    pub(super) fn lay(&mut self, at: &[f64], dt: f64) {
        let back = at.iter().copied().fold(f64::INFINITY, f64::min);
        if !back.is_finite() {
            return;
        }
        // The first patches have only part of what they should, so the count begins with a whole one ahead of every nozzle.
        let ahead = at.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let from = *self.from.get_or_insert(ahead);
        for (k, &x) in at.iter().enumerate().filter(|(_, x)| **x >= from) {
            let mut row = 0;
            let mut ends = from + PATCH;
            while x >= ends {
                (row, ends) = (row + 1, ends + PATCH);
            }
            while self.open.len() <= row {
                self.open.push_back(vec![0.0; at.len()]);
            }
            if let Some(t) = self.open.get_mut(row).and_then(|r| r.get_mut(k)) {
                *t += dt;
            }
        }
        if back - DONE > from + PATCH {
            self.from = Some(from + PATCH);
            if let Some(row) = self.open.pop_front() {
                self.done.push_back(row.into_iter().map(|t| t / self.due).collect());
            }
            if self.done.len() > KEPT {
                self.done.pop_front();
            }
        }
    }

    /// Forgets what is laid: the nozzles have been shut, or it stands.
    pub(super) fn begin(&mut self) {
        *self = Self { due: self.due, ..Self::default() };
    }

    /// The least, the most and the standard deviation of what the last patches had, of what they should.
    pub(super) fn evenness(&self) -> (f64, f64, f64) {
        let all = || self.done.iter().flatten().copied();
        let n = f64::from(u32::try_from(all().count()).unwrap_or(0));
        if n == 0.0 {
            return (0.0, 0.0, 0.0);
        }
        let mean = all().sum::<f64>() / n;
        let spread = all().map(|d| (d - mean) * (d - mean)).sum::<f64>() / n;
        (all().fold(f64::INFINITY, f64::min), all().fold(0.0, f64::max), libm::sqrt(spread))
    }
}
