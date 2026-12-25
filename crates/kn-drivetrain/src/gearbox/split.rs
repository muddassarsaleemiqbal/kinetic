//! A tractor's hydro-mechanical power-split CVT (`gearbox_power_split`, `machines-drivetrain.md` §4.5; Renius ch. 6):
//! the engine drives a planetary set's carrier, and through the hydrostatic leg its sun; the ring is the output. The
//! hydrostatic leg is a variable ratio `ω_sun = r_h ω_engine` here (one rigid geared row) with its losses one friction
//! row on the sun at the leg's efficiency, as a mesh's (`docs/decisions.md` §207): the pump and motor themselves, as
//! `kn-net-fluid` machines, are 1.19's coupling. By Willis, `ω_ring = ((1 + k) − r_h) ω_engine / k`: full mechanical
//! where `r_h = 0` (the leg carries no power), standstill where `r_h = 1 + k` with the engine turning (active
//! standstill, the leg holding the output's torque).

use kn_units::NewtonMeters;

use super::mesh::MeshLoss;
use super::planetary::Planetary;
use crate::line::{Driveline, Motion, Part, Plan, RIGID, RowId, RowKind, Shaft, Solved};

/// A power split.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PowerSplit {
    set: Planetary,
    sun: Shaft,
    leg: RowId,
    loss: MeshLoss,
    hydro: f64,
    most: f64,
    torque: f64,
}

impl PowerSplit {
    /// A split from `engine` (the carrier) through the hydrostatic leg to `sun`, to `ring`, of `z_s` sun and `z_r` ring
    /// teeth, its leg turning the sun at up to `most` times the engine's speed either way at `efficiency`.
    pub fn new(
        line: &mut Driveline,
        [engine, sun, ring]: [Shaft; 3],
        teeth: (f64, f64),
        most: f64,
        efficiency: f64,
    ) -> Self {
        let set = Planetary::new(line, (Some(sun), Some(ring), Some(engine)), teeth, 1.0);
        let leg = line.row((engine, 0.0), Some((sun, -1.0)), RowKind::friction(RIGID));
        let loss = MeshLoss::new(line, sun, efficiency);
        Self { set, sun, leg, loss, hydro: 0.0, most: most.abs(), torque: 0.0 }
    }

    /// Sets the hydrostatic leg's ratio, `ω_sun / ω_engine`, within its range.
    pub fn set_hydro(&mut self, ratio: f64) {
        if ratio.is_finite() {
            self.hydro = ratio.clamp(-self.most, self.most);
        }
    }

    /// The leg's ratio.
    #[must_use]
    pub const fn hydro(&self) -> f64 {
        self.hydro
    }

    /// The overall ratio's inverse, `ω_ring / ω_engine = ((1 + k) − r_h) / k`.
    #[must_use]
    pub fn speed_ratio(&self) -> f64 {
        let k = self.set.k();
        if k > 0.0 { ((1.0 + k) - self.hydro) / k } else { 0.0 }
    }

    /// The torque the leg put on the sun over the last step.
    #[must_use]
    pub const fn leg_torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }
}

impl Part for PowerSplit {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        plan.set_ratios(self.leg, self.hydro, -1.0);
        self.set.prepare(motion, plan);
        self.loss.prepare(plan, self.torque, motion.rate(self.sun));
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        self.set.settle(motion, solved);
        self.torque = -solved.force(self.leg);
        self.loss.settle(motion, solved);
    }

    fn heat(&self) -> f64 {
        self.loss.heat()
    }
}
