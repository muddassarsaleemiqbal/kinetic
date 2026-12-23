//! What a synchromesh box's gears and rings stand (`machines-drivetrain.md` §4.1): each gear's teeth in bending and
//! the pits in their faces, the clash of a sleeve driven home out of step, and the rings' linings.
//!
//! A sleeve pushed past its blocker ring meets its gear at `Δω`: the input side's inertia `J` winds up the shafts between
//! it and the vehicle, of stiffness `k`, to `T = Δω √(k J)` before it is turned to the gear's speed (its kinetic energy
//! in the step, `½ J Δω²`, as strain, `T² / 2 k`; the vehicle's inertia is thousands of times larger). `k` is the
//! input's shaft in series with the output's line seen through the gear, `1/k = 1/k_in + i²/k_out`. Taken in closed form,
//! since that wind-up lasts under a hundredth of a second and a 240 Hz step would clip it. The gear's teeth carry it: past
//! their static strength they shear, short of it they spend a share of their life.

use kn_units::{Joules, KilogramMetersSquared, NewtonMeters, NewtonMetersPerRadian, RadiansPerSecond};

use super::tooth::{PITTED, Tooth};

/// A gear's weaker pinion and what turns it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct GearTeeth {
    /// Its teeth.
    pub tooth: Tooth,
    /// The pinion's torque over the box's input torque (the constant-mesh pair's ratio on a countershaft box).
    pub step: f64,
}

/// What a synchromesh box stands.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BoxStrength {
    /// Each gear's teeth; none for a direct gear, which has no mesh.
    pub gears: Vec<Option<GearTeeth>>,
    /// The input shaft's stiffness.
    pub input: NewtonMetersPerRadian,
    /// The stiffness of the output's line to the vehicle.
    pub output: NewtonMetersPerRadian,
    /// The inertia that turns with the input while the clutch is open: its shaft, gears and the clutch's disc.
    pub inertia: KilogramMetersSquared,
    /// The slip work a gear's ring and cone take before the lining is gone and it no longer holds the sleeve back.
    pub ring: Joules,
}

/// How a box's gears and rings stand.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Condition {
    make: BoxStrength,
    /// The share of each gear's teeth's life gone; a tooth is off at 1.
    spent: Vec<f64>,
    /// The share of each gear's faces that is pits.
    #[serde(default)]
    pitted: Vec<f64>,
    /// Each ring's slip work, J.
    rubbed: Vec<f64>,
}

impl Condition {
    pub(super) fn new(make: BoxStrength, gears: usize) -> Self {
        Self { make, spent: vec![0.0; gears], pitted: vec![0.0; gears], rubbed: vec![0.0; gears] }
    }

    /// The box's input torque that snaps gear `g`'s teeth, if it has any.
    pub(super) fn holds(&self, g: usize) -> Option<f64> {
        let teeth = self.teeth(g)?;
        Some(teeth.tooth.breaks().value() / teeth.step.abs().max(1e-9))
    }

    fn teeth(&self, g: usize) -> Option<GearTeeth> {
        let new = self.make.gears.get(g).copied().flatten()?;
        Some(GearTeeth { tooth: new.tooth.worn(self.pitted(g)), ..new })
    }

    /// The share of gear `g`'s faces that is pits.
    pub(super) fn pitted(&self, g: usize) -> f64 {
        self.pitted.get(g).copied().unwrap_or(0.0)
    }

    /// The share of gear `g`'s life gone.
    pub(super) fn spent(&self, g: usize) -> f64 {
        self.spent.get(g).copied().unwrap_or(0.0)
    }

    /// Whether gear `g`'s teeth are off.
    pub(super) fn broken(&self, g: usize) -> bool {
        self.spent(g) >= 1.0
    }

    /// Loads gear `g`'s teeth `loads` times with `torque` N·m on the box's input.
    pub(super) fn load(&mut self, g: usize, torque: f64, loads: f64) {
        let Some(teeth) = self.teeth(g) else { return };
        let on = NewtonMeters::new(torque * teeth.step);
        let (share, pits) = (loads * teeth.tooth.spends(on), PITTED * loads * teeth.tooth.pits(on));
        if let Some(s) = self.spent.get_mut(g) {
            *s = (*s + share).min(1.0);
        }
        if let Some(p) = self.pitted.get_mut(g) {
            *p = (*p + pits).min(1.0);
        }
    }

    /// Shears gear `g`'s teeth.
    pub(super) fn shear(&mut self, g: usize) {
        if let Some(s) = self.spent.get_mut(g) {
            *s = 1.0;
        }
    }

    /// How often gear `g`'s pinion turned in `dt` s with the input at `rate` rad/s.
    pub(super) fn turns(&self, g: usize, rate: f64, dt: f64) -> f64 {
        let step = self.teeth(g).map_or(1.0, |t| t.step.abs().max(1e-9));
        rate.abs() * dt / (core::f64::consts::TAU * step)
    }

    /// Wears gear `g`'s ring with `heat` J of slip.
    pub(super) fn rub(&mut self, g: usize, heat: f64) {
        if let Some(r) = self.rubbed.get_mut(g) {
            *r += heat;
        }
    }

    /// Whether gear `g`'s ring still holds its sleeve back.
    pub(super) fn balks(&self, g: usize) -> bool {
        self.rubbed.get(g).is_none_or(|&r| r < self.make.ring.value())
    }

    /// The input torque of a sleeve driven home in a gear of `ratio` at `slip`.
    pub(super) fn clash(&self, ratio: f64, slip: RadiansPerSecond) -> f64 {
        let (into, out) = (self.make.input.value().max(1e-9), self.make.output.value().max(1e-9));
        let stiff = 1.0 / (1.0 / into + ratio * ratio / out);
        slip.value().abs() * (stiff * self.make.inertia.value()).sqrt()
    }

    /// New gears and rings.
    pub(super) fn renew(&mut self) {
        self.spent.fill(0.0);
        self.pitted.fill(0.0);
        self.rubbed.fill(0.0);
    }
}
