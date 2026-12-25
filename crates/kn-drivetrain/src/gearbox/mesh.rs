//! A gear mesh's loss (`machines-drivetrain.md` §4, after ISO/TR 14179-2 and Ohlendorf: `η ≈ 98.5–99.2 %` a spur or
//! helical stage, `≈ 97 %` a bevel or hypoid one; NASA's computed spur sets, their bearings left out, 98.6 to 99.9 % over a twentieth of
//! full load, NTRS 19800010132): a Coulomb friction on the driving shaft whose cap follows the
//! torque the mesh carried, so an ideal ratio coupling and this one row give the stage's efficiency in both directions
//! of power.
//!
//! Driving through the mesh, the input must give `τ_m / η` for the `τ_m` the mesh carries, so the loss is
//! `τ_m (1/η − 1)`; back-driven, the input gets `η τ_m`, the loss `τ_m (1 − η)`. The cap is set from the last step's
//! mesh torque, a step late; the friction itself is solved in the step's block, so it never drives the shaft and
//! sticks when it stops.

use crate::line::{Driveline, Motion, Plan, RowId, RowKind, Shaft, Solved};

/// A mesh's loss row on one shaft.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct MeshLoss {
    row: Option<RowId>,
    shaft: Shaft,
    efficiency: f64,
    heat: f64,
    /// Its shaft's rate at the step's start, rad/s.
    #[serde(default)]
    start: f64,
}

impl MeshLoss {
    /// A loss of efficiency `efficiency` (in (0, 1]; 1 or more makes no row) on `shaft` against its housing.
    pub fn new(line: &mut Driveline, shaft: Shaft, efficiency: f64) -> Self {
        let efficiency = if efficiency.is_finite() { efficiency.clamp(0.05, 1.0) } else { 1.0 };
        let row = (efficiency < 1.0).then(|| line.row((shaft, 1.0), None, RowKind::OPEN));
        Self { row, shaft, efficiency, heat: 0.0, start: 0.0 }
    }

    /// The efficiency.
    #[must_use]
    pub const fn efficiency(&self) -> f64 {
        self.efficiency
    }

    /// Sets the loss for a step from the mesh torque `torque` on its shaft over the last step and the shaft's rate
    /// `rate`: driving (the mesh holds the shaft back, `τ ω < 0`) or back-driven.
    pub fn prepare(&mut self, plan: &mut Plan<'_>, torque: f64, rate: f64) {
        self.start = rate;
        let Some(row) = self.row else { return };
        let share = if torque * rate < 0.0 { 1.0 / self.efficiency - 1.0 } else { 1.0 - self.efficiency };
        plan.set(row, RowKind::friction(share * torque.abs()));
    }

    /// After a step: counts what it rubbed away.
    pub fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        let mean = 0.5 * (self.start + motion.rate(self.shaft));
        self.heat += (-self.force(solved) * mean * motion.step()).max(0.0);
    }

    /// The heat it has made since it was built, J, for a part that settles it.
    #[must_use]
    pub const fn heat(&self) -> f64 {
        self.heat
    }

    /// The torque it put on its shaft over the last step.
    #[must_use]
    pub fn force(&self, solved: &Solved<'_>) -> f64 {
        self.row.map_or(0.0, |r| solved.force(r))
    }
}
