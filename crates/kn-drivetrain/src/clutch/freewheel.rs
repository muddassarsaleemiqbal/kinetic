//! An overrunning clutch (`clutch_overrunning`, `machines-drivetrain.md` §2.3): a one-way row, `ω_out − ω_in ≥ 0`,
//! `λ ≥ 0`, so the input drives the output forward and the output overruns it freely (a sprag or roller freewheel:
//! Budynas and Nisbett, *Shigley's Mechanical Engineering Design*, 10th ed. 2015, chapter 16). A PTO implement's
//! overrunning coupling, a starter pinion, a converter's stator.

use kn_units::NewtonMeters;

use crate::line::{Driveline, Motion, Part, Plan, RowId, RowKind, Shaft, Solved};

/// A freewheel from `input` to `output`, or a one-way brake on `input` (a converter's stator against its housing)
/// when it has no output.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Freewheel {
    row: RowId,
    torque: f64,
}

impl Freewheel {
    /// A freewheel: `output` may turn faster than `input` (forward) but never slower; with no output, `input` may
    /// turn forward but never back.
    pub fn new(line: &mut Driveline, input: Shaft, output: Option<Shaft>) -> Self {
        let row = match output {
            Some(o) => line.row((o, 1.0), Some((input, -1.0)), RowKind::OneWay { rate: 0.0 }),
            None => line.row((input, 1.0), None, RowKind::OneWay { rate: 0.0 }),
        };
        Self { row, torque: 0.0 }
    }

    /// The torque it carried over the last step onto its output (on a one-way brake, onto its shaft).
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// Whether it carried torque over the last step (locked) rather than overrunning.
    #[must_use]
    pub fn locked(&self) -> bool {
        self.torque > 0.0
    }
}

impl Part for Freewheel {
    fn prepare(&mut self, _motion: &Motion<'_>, _plan: &mut Plan<'_>) {}

    fn settle(&mut self, _motion: &Motion<'_>, solved: &Solved<'_>) {
        self.torque = solved.force(self.row);
    }
}
