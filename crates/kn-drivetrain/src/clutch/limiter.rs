//! Torque limiters (`torque_limiter`, `machines-drivetrain.md` §2.3).
//!
//! - A **shear bolt** couples rigidly until the torque reaches `τ_shear = n τ_u A_s r_bolt` (a bolt in single shear
//!   at its ultimate shear strength over its stress area, at its pitch radius: Budynas and Nisbett, *Shigley's
//!   Mechanical Engineering Design*, 10th ed. 2015, §8-12), then lets go for good until a new bolt is fitted. It is
//!   a bounded row at that cap: the step whose torque would pass it slips at exactly the cap, and the bolt is gone.
//! - A **friction slip clutch** is a spring-preloaded [`Clutch`](super::Clutch) held at its clamp.

use kn_units::{Meters, NewtonMeters, Pascals, SquareMeters};

use super::plate::stuck;
use crate::line::{Driveline, Motion, Part, Plan, RowId, RowKind, Shaft, Solved};

/// A shear-bolt coupling between two shafts.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ShearBolt {
    row: RowId,
    strength: f64,
    sheared: bool,
    peak: f64,
    /// The torque it gave its output over the last step.
    torque: f64,
}

impl ShearBolt {
    /// `bolts` bolts of ultimate shear strength `shear` over stress area `area` at radius `radius`, joining `input`
    /// to `output`.
    pub fn new(
        line: &mut Driveline,
        (input, output): (Shaft, Shaft),
        bolts: f64,
        shear: Pascals,
        area: SquareMeters,
        radius: Meters,
    ) -> Self {
        let strength = bolts * shear.value() * area.value() * radius.value();
        let row = line.row((input, 1.0), Some((output, -1.0)), RowKind::friction(strength));
        Self { row, strength, sheared: false, peak: 0.0, torque: 0.0 }
    }

    /// Anything that lets go for good at `strength`: a shaft's own (`shaft::ShaftTube::breaks`).
    pub fn rated(line: &mut Driveline, (input, output): (Shaft, Shaft), strength: NewtonMeters) -> Self {
        let strength = strength.value();
        let row = line.row((input, 1.0), Some((output, -1.0)), RowKind::friction(strength));
        Self { row, strength, sheared: false, peak: 0.0, torque: 0.0 }
    }

    /// The torque that shears it, `n τ_u A_s r`.
    #[must_use]
    pub const fn strength(&self) -> NewtonMeters {
        NewtonMeters::new(self.strength)
    }

    /// Whether it has sheared.
    #[must_use]
    pub const fn sheared(&self) -> bool {
        self.sheared
    }

    /// The largest torque it has carried.
    #[must_use]
    pub const fn peak(&self) -> NewtonMeters {
        NewtonMeters::new(self.peak)
    }

    /// The torque it gave its output over the last step.
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// Cuts it: it has failed by something other than its torque.
    pub const fn cut(&mut self) {
        self.sheared = true;
    }

    /// Fits a new bolt.
    pub fn refit(&mut self) {
        self.sheared = false;
    }
}

impl Part for ShearBolt {
    fn prepare(&mut self, _motion: &Motion<'_>, plan: &mut Plan<'_>) {
        plan.set(self.row, if self.sheared { RowKind::OPEN } else { RowKind::friction(self.strength) });
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        self.torque = -solved.force(self.row);
        let f = self.torque.abs();
        self.peak = self.peak.max(f);
        // Slipping at its cap: the torque asked for was more than the bolt holds.
        if !self.sheared && !stuck(solved.rate(self.row), motion.fastest()) && f >= self.strength * (1.0 - 1e-9) {
            self.sheared = true;
        }
    }
}
