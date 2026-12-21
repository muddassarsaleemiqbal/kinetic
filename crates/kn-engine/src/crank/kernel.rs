//! Each cylinder's cumulative work table over the crank angle, and the step's angle-averaged torque from it.
//!
//! A cylinder's cycle `n` starts at its IVC, `θ_n = φ_k + θ_IVC + n · period`. Its work table `W_n(α)` (from
//! `combustion`) gives `∫ p dV` from that start; the torque at an angle is the table's slope there, and the step's
//! torque is `(W(θ₁) − W(θ₀)) / (θ₁ − θ₀)`, exact in work at every speed (the design's corrected angle average).
//! Two cycles are held: the current one, whose interval the committed angle lies in, and the next, computed ahead.
//! Turning back past the current cycle's IVC (a rock-back) reads the current table's own gas-exchange tail, which is
//! the previous cycle's intake stroke at today's pressures.

use crate::combustion::{POINTS, Table};

/// One cycle's pressure and cumulative work at the table's points.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Trace {
    /// The cycle index.
    pub cycle: i64,
    /// Pressure, Pa.
    pub p: Vec<f64>,
    /// Work from IVC, J.
    pub work: Vec<f64>,
}

impl Trace {
    /// An empty trace for cycle `cycle`.
    #[must_use]
    pub fn new(cycle: i64) -> Self {
        Self { cycle, p: vec![0.0; POINTS], work: vec![0.0; POINTS] }
    }

    /// Work from IVC at `alpha` (rad after IVC, within the cycle), interpolated linearly in angle.
    #[must_use]
    pub fn work_at(&self, table: &Table, alpha: f64) -> f64 {
        let th = alpha + table.ivc();
        let j = table.theta.partition_point(|&t| t <= th).clamp(1, POINTS - 1);
        let get = |v: &[f64], i: usize| v.get(i).copied().unwrap_or(0.0);
        let (t0, t1) = (get(&table.theta, j - 1), get(&table.theta, j));
        let (w0, w1) = (get(&self.work, j - 1), get(&self.work, j));
        let f = ((th - t0) / (t1 - t0)).clamp(0.0, 1.0);
        w0 + f * (w1 - w0)
    }

    /// The work over the whole cycle, J.
    #[must_use]
    pub fn total(&self) -> f64 {
        self.work.last().copied().unwrap_or(0.0)
    }
}

/// A cylinder's two held cycles.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Traces {
    /// The two slots, by cycle parity.
    pub slots: [Trace; 2],
    /// The cycle the committed angle lies in.
    pub current: i64,
}

impl Traces {
    /// Two empty slots with cycle `current` current.
    #[must_use]
    pub fn new(current: i64) -> Self {
        Self { slots: [Trace::new(current), Trace::new(current + 1)], current }
    }

    /// The slot holding cycle `n`, if held.
    #[must_use]
    pub fn get(&self, n: i64) -> Option<&Trace> {
        self.slots.iter().find(|t| t.cycle == n)
    }

    /// The slot to write cycle `n` into (the one not holding the current cycle), relabelled to `n`.
    pub fn claim(&mut self, n: i64) -> Option<&mut Trace> {
        let current = self.current;
        let slot = self.slots.iter_mut().find(|t| t.cycle != current || n == current)?;
        slot.cycle = n;
        Some(slot)
    }

    /// Work at the absolute crank angle `theta` (rad) on a scale continuous across the current and the next cycle,
    /// for a cylinder whose cycle 0 starts at `start`.
    #[must_use]
    pub fn work(&self, table: &Table, start: f64, theta: f64) -> f64 {
        let period = table.period;
        let alpha = theta - (start + period * i64_to_f64(self.current));
        let Some(cur) = self.get(self.current) else { return 0.0 };
        if alpha >= period {
            let next = self.get(self.current + 1).map_or(0.0, |t| t.work_at(table, (alpha - period).min(period)));
            cur.total() + next
        } else if alpha >= 0.0 {
            cur.work_at(table, alpha)
        } else {
            // The previous cycle's tail, read from this cycle's own; no further back than its exhaust stroke.
            let evo = table.theta.get(crate::combustion::EVO).copied().unwrap_or(0.0) - table.ivc();
            cur.work_at(table, (alpha + period).max(evo)) - cur.total()
        }
    }
}

/// An `i64` as `f64` (cycle counts stay far below 2⁵³).
#[must_use]
pub fn i64_to_f64(n: i64) -> f64 {
    let hi = i32::try_from(n >> 32).unwrap_or(0);
    let lo = u32::try_from(n & 0xFFFF_FFFF).unwrap_or(0);
    f64::from(hi) * 4_294_967_296.0 + f64::from(lo)
}
