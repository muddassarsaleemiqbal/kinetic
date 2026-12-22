//! A clutch disc's hub damper (`machines-drivetrain.md` §2.2): springs in the disc between its facings and its splined hub,
//! soft for a few degrees and stiff past them, so an engine's firing pulses shake neither a gearbox idling in neutral nor
//! one that drives.
//!
//! Three compliant couplings side by side ([`Torsion`]): the idle springs, always in; the main springs, which a gap of the
//! idle stage's travel either way leaves out until it is used up; and the stop pins' own gap, rigid past it. The rubbing
//! washers between disc and hub give each stage its hysteresis, a friction of the stage's torque that the solver holds to
//! exactly. So the torque against the twist is the two straight lines of a maker's curve, `T = k₁ φ` to `φ₁` and
//! `T = k₁ φ₁ + k₂ (φ − φ₁)` on, with a band of twice the friction (Naunheimer et al., *Automotive Transmissions*, 2nd ed.
//! 2011, §9.1).

use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters, NewtonMetersPerRadian, Radians};

use super::torsion::{Torsion, TorsionSpec};
use crate::line::{Driveline, Motion, Part, Plan, RowId, RowKind, Shaft, Solved};

/// One stage of a hub damper.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HubStage {
    /// The slope of its torque with the twist.
    pub stiffness: NewtonMetersPerRadian,
    /// The twist, either way from the middle, at which it ends.
    pub until: Radians,
    /// Its washers' friction.
    pub friction: NewtonMeters,
}

/// A clutch disc's two-stage hub damper, between the disc's shaft and the gearbox's input.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct HubDamper {
    stages: [HubStage; 2],
    springs: [Torsion; 3],
    washers: RowId,
    heat: f64,
    start: f64,
    ends: [Shaft; 2],
}

impl HubDamper {
    /// A damper from `disc` to `hub`, its idle stage and then its main one, untwisted.
    pub fn new(line: &mut Driveline, (disc, hub): (Shaft, Shaft), stages: [HubStage; 2]) -> Self {
        let [idle, main] = stages;
        let plain = NewtonMeterSecondsPerRadian::ZERO;
        let mut torsion = |stiffness: Option<f64>, gap: f64| {
            let spec = TorsionSpec {
                stiffness: stiffness.map(NewtonMetersPerRadian::new),
                damping: plain,
                lash: Radians::new(2.0 * gap),
            };
            Torsion::new(line, (disc, 1.0), (hub, -1.0), spec)
        };
        let rest = (main.stiffness.value() - idle.stiffness.value()).max(0.0);
        let springs = [
            torsion(Some(idle.stiffness.value()), 0.0),
            torsion(Some(rest), idle.until.value()),
            torsion(None, main.until.value()),
        ];
        let washers = line.row((disc, 1.0), Some((hub, -1.0)), RowKind::OPEN);
        Self { stages, springs, washers, heat: 0.0, start: 0.0, ends: [disc, hub] }
    }

    /// Its twist at the last step's end.
    #[must_use]
    pub const fn twist(&self) -> Radians {
        let [idle, ..] = &self.springs;
        idle.twist()
    }

    /// Whether it stood in its main stage at the last step's end.
    #[must_use]
    pub fn driving(&self) -> bool {
        let [idle, _] = &self.stages;
        self.twist().value().abs() > idle.until.value()
    }

    fn slip(&self, motion: &Motion<'_>) -> f64 {
        let [disc, hub] = self.ends;
        motion.rate(disc) - motion.rate(hub)
    }
}

impl Part for HubDamper {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        for spring in &mut self.springs {
            spring.prepare(motion, plan);
        }
        let [idle, main] = &self.stages;
        let friction = if self.driving() { main.friction } else { idle.friction };
        plan.set(self.washers, RowKind::friction(friction.value()));
        self.start = self.slip(motion);
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        for spring in &mut self.springs {
            spring.settle(motion, solved);
        }
        let rubbed = -solved.force(self.washers) * 0.5 * (self.start + solved.rate(self.washers)) * motion.step();
        self.heat += rubbed.max(0.0);
    }

    fn heat(&self) -> f64 {
        self.heat
    }
}
