//! A wet multi-plate clutch (`clutch_wet`, `machines-drivetrain.md` §2.3): a friction clutch clamped by its piston,
//! `F = max(0, p A − F_return)`, and dragged by the oil between its plates while open.
//!
//! The open pack's drag is Petroff's shear of the film between each pair of faces, `τ = N μ_oil π (r_o⁴ − r_i⁴) /
//! (2 h) · Δω` (a flat annulus of film `h` thick sheared at `Δω r`, integrated over the face: Petroff 1883, as in
//! Budynas and Nisbett, *Shigley's Mechanical Engineering Design*, 10th ed. 2015, §12-4), carried by a symmetric damper
//! row between the two shafts (§3.1: a drive's damping is diagonal only and cannot carry the cross term).
//!
//! Turning, one plate flings the oil out of the gap: a film whose speed grows across it from nothing to `ω r` lets
//! `Q = π ρ ω² r² h³ / (20 μ)` through at radius `r` (the radial momentum of a thin film with no pressure along it; the
//! same term in *Chinese Journal of Mechanical Engineering* 32, 2019, doi 10.1186/s10033-019-0343-9). Where that is more
//! than the pack is fed the film breaks up and wets the share `Q_fed / Q` of the ring there. So the drag rises with the
//! speed to a newton metre or a few and then falls away as its inverse, as tests of open packs show (`docs/decisions.md`
//! §1260). What air and mist drag past that is left out.
//!
//! The design's
//! centrifugal pressure on an unbalanced piston is left out: it needs the piston's oil cavity, which no part gives yet.

use kn_units::{Joules, Meters, NewtonMeters, Newtons, PascalSeconds, Pascals, SquareMeters};

use super::plate::{Clutch, ClutchSpec};
use crate::line::{Driveline, Motion, Part, Plan, RowId, RowKind, Shaft, Solved};

/// What an open pack is fed, m³/s for each m² of its faces: 0.2 L/min for a gap of 140 cm² (estimate; a box gives its open
/// packs less than those that slip), and its oil's density, kg/m³.
const FED: f64 = 2.5e-4;
const DENSITY: f64 = 860.0;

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
    /// The open pack's viscous drag coefficient with its plates `slip` rad/s apart, N·m·s/rad: `N μ π (r_o⁴ − r_i⁴) / (2 h)`
    /// with the gaps full, and less where the film has broken up.
    #[must_use]
    pub fn drag(&self, slip: f64) -> f64 {
        let pi = core::f64::consts::PI;
        let (o, i) = (self.plates.outer.value(), self.plates.inner.value());
        let (h, mu) = (self.gap.value(), self.oil.value());
        if h <= 0.0 || o <= i {
            return 0.0;
        }
        // The film is whole out to the radius where it lets through what it is fed; past that it wets `(r_c / r)²` of the ring.
        let fed = FED * pi * (o * o - i * i);
        let whole = 20.0 * mu * fed / (pi * DENSITY * h * h * h);
        let edge = if slip * slip * o * o <= whole { o * o } else { whole / (slip * slip) };
        let from = edge.max(i * i);
        let ring = 0.25 * (from * from - i.powi(4)) + 0.5 * edge * (o * o - from);
        self.plates.faces * mu * 2.0 * pi * ring / h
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
    /// What its drag put on its input over the last step, N·m.
    #[serde(default)]
    dragged: f64,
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
        Self { spec, plates, drag, pressure: 0.0, drag_start: 0.0, drag_heat: 0.0, dragged: 0.0 }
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
        self.plates.torque() + NewtonMeters::new(self.dragged)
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
        let c = self.spec.drag(self.plates.start_slip());
        let open = self.plates.clamp().value() <= 0.0;
        plan.set(self.drag, if open && c > 0.0 { RowKind::damper(c) } else { RowKind::OPEN });
        self.drag_start = self.plates.start_slip();
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        self.plates.settle(motion, solved);
        let f = solved.force(self.drag);
        self.dragged = f;
        self.drag_heat += (-f * 0.5 * (self.drag_start + solved.rate(self.drag)) * motion.step()).max(0.0);
    }

    fn heat(&self) -> f64 {
        self.heat_made().value()
    }
}

#[cfg(test)]
mod tests {
    use kn_units::KilogramMetersSquared;

    use super::*;
    use crate::clutch::Stribeck;

    /// A box's pack of ten faces, 75 to 100 mm, half a millimetre apart in oil of 10 mPa·s. Its gaps full, it drags 0.0215 N·m·s/rad by Petroff.
    /// Each gap is fed 3.44e-6 m³/s, which the plates fling out at 14.3 rad/s at their outer edge (`ω² r² = 20 μ Q / (π ρ h³)`): it drags most
    /// a little past that, some 0.35 N·m, and at 300 rad/s, its film broken up everywhere, `20 N μ² Q (r_o² − r_i²) / (ρ h⁴ ω)` = 0.0186 N·m.
    #[test]
    fn an_open_pack_flings_its_oil_out() {
        let spec = WetSpec {
            plates: ClutchSpec {
                faces: 10.0,
                outer: Meters::new(0.1),
                inner: Meters::new(0.075),
                friction: Stribeck::flat(0.12),
                runaway: KilogramMetersSquared::new(0.0),
            },
            piston: SquareMeters::new(0.012),
            spring: Newtons::new(600.0),
            oil: PascalSeconds::new(0.01),
            gap: Meters::new(5e-4),
        };
        let torque = |slip: f64| spec.drag(slip) * slip;
        assert!((spec.drag(5.0) - 0.021_476).abs() < 1e-5 && (spec.drag(14.2) - 0.021_476).abs() < 1e-5);
        let most = (1..400).map(|w| torque(f64::from(w))).fold(0.0, f64::max);
        println!("{most} N·m at the most, {} at 300 rad/s", torque(300.0));
        assert!((0.3..0.4).contains(&most) && (torque(300.0) - 0.018_65).abs() < 1e-5);
    }
}
