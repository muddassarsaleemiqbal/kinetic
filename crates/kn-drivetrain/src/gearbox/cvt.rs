//! A belt or chain CVT (`gearbox_cvt`, `machines-drivetrain.md` §4.5): a geared row from input to output whose ratio
//! `i = ω_in / ω_out` is set each step within `[i_min, i_max]`, holding while the torque on the input pulley is within
//! the clamping friction's `τ_max = 2 μ F r_p / cos α` and slipping at it beyond (a V-belt's wedge on two sheave faces:
//! Budynas and Nisbett, *Shigley's Mechanical Engineering Design*, 10th ed. 2015, §17-2, the wedge's `1 / sin` there
//! taken as the design gives it). The input pulley's pitch radius follows the ratio with the two radii's sum held,
//! `r_in = S / (1 + i)`, which is the belt's length to first order (an **estimate** of the geometry: the exact length
//! adds the wrap's change, `docs/decisions.md` §212).

use kn_units::{Meters, NewtonMeters, Newtons, Radians};

use super::mesh::MeshLoss;
use crate::clutch::stuck;
use crate::line::{Driveline, Motion, Part, Plan, RowId, RowKind, Shaft, Solved};

/// A CVT's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CvtSpec {
    /// The least and greatest ratio.
    pub range: [f64; 2],
    /// The two pulleys' pitch radii summed.
    pub radii: Meters,
    /// The belt's friction on the sheaves.
    pub friction: f64,
    /// The sheaves' half-angle.
    pub sheave: Radians,
    /// The share of its input's torque it passes on: the belt's bending and creeping, and its pump, take the rest.
    pub efficiency: f64,
}

/// A CVT.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Cvt {
    spec: CvtSpec,
    input: Shaft,
    output: Shaft,
    row: RowId,
    loss: MeshLoss,
    ratio: f64,
    clamp: f64,
    torque: f64,
    slipping: bool,
}

impl Cvt {
    /// A CVT from `input` to `output` at its greatest ratio, unclamped.
    pub fn new(line: &mut Driveline, input: Shaft, output: Shaft, spec: CvtSpec) -> Self {
        let ratio = spec.range[1];
        let row = line.row((input, 1.0), Some((output, -ratio)), RowKind::OPEN);
        let loss = MeshLoss::new(line, input, spec.efficiency);
        Self { spec, input, output, row, loss, ratio, clamp: 0.0, torque: 0.0, slipping: false }
    }

    /// Asks for a ratio, held within the range.
    pub fn set_ratio(&mut self, ratio: f64) {
        let [lo, hi] = self.spec.range;
        if ratio.is_finite() {
            self.ratio = ratio.clamp(lo, hi);
        }
    }

    /// The ratio.
    #[must_use]
    pub const fn ratio(&self) -> f64 {
        self.ratio
    }

    /// Sets the sheaves' clamping force.
    pub fn set_clamp(&mut self, force: Newtons) {
        self.clamp = force.value().max(0.0);
    }

    /// The input pulley's pitch radius at the ratio, `S / (1 + i)`.
    #[must_use]
    pub fn pitch(&self) -> Meters {
        Meters::new(self.spec.radii.value() / (1.0 + self.ratio))
    }

    /// The torque the belt holds on the input pulley, `2 μ F r_p / cos α`.
    #[must_use]
    pub fn capacity(&self) -> NewtonMeters {
        let c = libm::cos(self.spec.sheave.value());
        let t = if c > 0.0 { 2.0 * self.spec.friction * self.clamp * self.pitch().value() / c } else { 0.0 };
        NewtonMeters::new(t)
    }

    /// The torque on its input over the last step.
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// Whether the belt slipped over the last step.
    #[must_use]
    pub const fn slipping(&self) -> bool {
        self.slipping
    }
}

impl Part for Cvt {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        plan.set_ratios(self.row, 1.0, -self.ratio);
        plan.set(self.row, RowKind::friction(self.capacity().value()));
        self.loss.prepare(plan, self.torque, motion.rate(self.input));
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        self.torque = solved.force(self.row);
        let slip = motion.rate(self.input) - self.ratio * motion.rate(self.output);
        self.slipping = !stuck(slip, motion.fastest());
    }
}
