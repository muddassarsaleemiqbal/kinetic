//! A fixed gear stage (`gearbox_fixed`, `machines-drivetrain.md` §5.2): two shafts meshed for good, `z₁ ω₁ + z₂ ω₂ = 0`
//! for an external mesh (the shafts turn opposite ways) or `z₁ ω₁ − z₂ ω₂ = 0` for an internal one, with its mesh
//! loss (Budynas and Nisbett, *Shigley's Mechanical Engineering Design*, 10th ed. 2015, eq. 13-29).

use kn_units::NewtonMeters;

use super::mesh::MeshLoss;
use crate::line::{CouplingId, Driveline, Motion, Part, Plan, Shaft, Solved};

/// How two gears mesh.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mesh {
    /// Two external gears: the shafts turn opposite ways.
    External,
    /// A pinion inside a ring, or two gears through an idler: the same way.
    Internal,
}

/// A fixed stage.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct GearStage {
    input: Shaft,
    output: Shaft,
    teeth: [f64; 2],
    coupling: CouplingId,
    loss: MeshLoss,
    force: f64,
}

impl GearStage {
    /// A stage from `input` (`z₁` teeth) to `output` (`z₂`), of `efficiency` (1 for none lost).
    pub fn new(
        line: &mut Driveline,
        (input, z1): (Shaft, f64),
        (output, z2): (Shaft, f64),
        mesh: Mesh,
        efficiency: f64,
    ) -> Self {
        let z2s = match mesh {
            Mesh::External => z2,
            Mesh::Internal => -z2,
        };
        let coupling = line.couple(&[(input, z1), (output, z2s)]);
        let loss = MeshLoss::new(line, input, efficiency);
        Self { input, output, teeth: [z1, z2s], coupling, loss, force: 0.0 }
    }

    /// The output's speed over the input's, `−z₁ / z₂` (external) or `z₁ / z₂` (internal).
    #[must_use]
    pub fn ratio(&self) -> f64 {
        let [a, b] = self.teeth;
        if b == 0.0 { 0.0 } else { -a / b }
    }

    /// The mesh torque on the input over the last step.
    #[must_use]
    pub fn input_torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.teeth[0] * self.force)
    }

    /// The mesh torque on the output over the last step.
    #[must_use]
    pub fn output_torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.teeth[1] * self.force)
    }

    /// The output shaft.
    #[must_use]
    pub const fn output(&self) -> Shaft {
        self.output
    }
}

impl Part for GearStage {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        self.loss.prepare(plan, self.teeth[0] * self.force, motion.rate(self.input));
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        self.force = solved.coupling(self.coupling);
        self.loss.settle(motion, solved);
    }

    fn heat(&self) -> f64 {
        self.loss.heat()
    }
}
