//! A wet multi-plate clutch (`clutch_wet`, `machines-drivetrain.md` §2.3): a friction clutch clamped by its piston,
//! `F = max(0, p A − F_return)`, and dragged by the oil between its plates while open.
//!
//! The open pack's drag is Petroff's shear of the film between each pair of faces, `τ = N μ_oil π (r_o⁴ − r_i⁴) /
//! (2 h) · Δω` (a flat annulus of film `h` thick sheared at `Δω r`, integrated over the face: Petroff 1883, as in
//! Budynas and Nisbett, *Shigley's Mechanical Engineering Design*, 10th ed. 2015, §12-4), carried by a symmetric damper
//! row between the two shafts (§3.1: a drive's damping is diagonal only and cannot carry the cross term). The design's
//! centrifugal pressure on an unbalanced piston is left out: it needs the piston's oil cavity, which no part gives yet.

use kn_units::{Joules, Meters, NewtonMeters, Newtons, PascalSeconds, Pascals, SquareMeters};

use super::plate::{Clutch, ClutchSpec};
use crate::line::{Driveline, Motion, Part, Plan, RowId, RowKind, Shaft, Solved};

/// A wet clutch's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WetSpec {
    /// The plates.
    pub plates: ClutchSpec,
    /// The apply piston's area.
    pub piston: SquareMeters,
    /// The return spring's force, which the oil must beat before the plates touch.
    pub spring: Newtons,
    /// The oil's dynamic viscosity at its temperature.
    pub oil: PascalSeconds,
    /// The oil film between an open pair of faces.
    pub gap: Meters,
}

impl WetSpec {
    /// The open pack's viscous drag coefficient, `N μ π (r_o⁴ − r_i⁴) / (2 h)`, N·m·s/rad.
    #[must_use]
    pub fn drag(&self) -> f64 {
        let (o, i) = (self.plates.outer.value(), self.plates.inner.value());
        let h = self.gap.value();
        if h > 0.0 {
            self.plates.faces * self.oil.value() * core::f64::consts::PI * (o.powi(4) - i.powi(4)) / (2.0 * h)
        } else {
            0.0
        }
    }
}

/// A wet multi-plate clutch, or a brake when it has no output shaft.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct WetClutch {
    spec: WetSpec,
    plates: Clutch,
    drag: RowId,
    pressure: f64,
    drag_start: f64,
    drag_heat: f64,
}

impl WetClutch {
    /// A wet clutch between `input` and `output`, or a brake on `input`, with no pressure on its piston.
    pub fn new(line: &mut Driveline, input: Shaft, output: Option<Shaft>, spec: WetSpec) -> Self {
        Self::geared(line, input, output.map(|o| (o, 1.0)), spec)
    }

    /// A wet pack on `input` driving `output` through a gear of ratio `ω_in / ω_out` ([`Clutch::geared`]).
    pub fn geared(line: &mut Driveline, input: Shaft, output: Option<(Shaft, f64)>, spec: WetSpec) -> Self {
        let plates = Clutch::geared(line, input, output, spec.plates);
        let drag = line.row((input, 1.0), output.map(|(o, i)| (o, -i)), RowKind::OPEN);
        Self { spec, plates, drag, pressure: 0.0, drag_start: 0.0, drag_heat: 0.0 }
    }

    /// Sets the viscosity of the oil between its plates, at the oil's temperature now.
    pub const fn set_oil(&mut self, viscosity: PascalSeconds) {
        self.spec.oil = viscosity;
    }

    /// Sets the apply pressure (from the valve body).
    pub fn set_pressure(&mut self, pressure: Pascals) {
        self.pressure = pressure.value();
        let force = self.pressure * self.spec.piston.value() - self.spec.spring.value();
        self.plates.set_clamp(Newtons::new(force));
    }

    /// The apply pressure.
    #[must_use]
    pub const fn pressure(&self) -> Pascals {
        Pascals::new(self.pressure)
    }

    /// The pressure that gives a capacity of `torque` stuck.
    #[must_use]
    pub fn pressure_for(&self, torque: NewtonMeters) -> Pascals {
        let a = self.spec.piston.value();
        let f = self.plates.clamp_for(torque).value() + self.spec.spring.value();
        Pascals::new(if a > 0.0 { f / a } else { 0.0 })
    }

    /// The plates' clutch.
    #[must_use]
    pub const fn plates(&self) -> &Clutch {
        &self.plates
    }

    /// The torque the pack carried over the last step on its input, friction and drag.
    #[must_use]
    pub fn torque(&self) -> NewtonMeters {
        self.plates.torque()
    }

    /// The heat made by slip and by oil shear.
    #[must_use]
    pub fn heat_made(&self) -> Joules {
        Joules::new(self.plates.slip_energy().value() + self.drag_heat)
    }
}

impl Part for WetClutch {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        self.plates.prepare(motion, plan);
        let c = self.spec.drag();
        let open = self.plates.clamp().value() <= 0.0;
        plan.set(self.drag, if open && c > 0.0 { RowKind::damper(c) } else { RowKind::OPEN });
        self.drag_start = self.plates.start_slip();
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        self.plates.settle(motion, solved);
        let f = solved.force(self.drag);
        self.drag_heat += (-f * 0.5 * (self.drag_start + solved.rate(self.drag)) * motion.step()).max(0.0);
    }

    fn heat(&self) -> f64 {
        self.heat_made().value()
    }
}
