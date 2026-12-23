//! A gear case's oil bath (`oil_bath`, `machines-drivetrain.md` §4's `τ_churn(ω, μ(T))`): what the wheels that dip in
//! it, the bearings that run in it and the teeth that carry through it take from the shaft that turns them.
//!
//! - **Churning.** A wheel of pitch radius `R` and width `b`, dipped `h` deep, drags the oil it meets with
//!   `τ = ½ ρ ω² R³ S C`, `S` its wetted face, rim and flanks. Changenet & Velex's measured fits give `C` in two regimes
//!   either side of `ω R b / ν = 6000` and `9000`, joined straight between ("Housing influence on churning losses in
//!   geared transmissions", *Journal of Mechanical Design* 130, 062603, 2008): in the lower one thick oil drags more, in
//!   the upper one its thickness no longer counts.
//! - **Bearings.** Palmgren's load-free moment of a rolling bearing, `10⁻⁷ f₀ (ν n)^⅔ d³` N·mm (`d` its mean
//!   diameter, mm, `n` in rpm, `ν` in mm²/s), and `160 × 10⁻⁷ f₀ d³` under `ν n = 2000` (Harris, *Rolling Bearing
//!   Analysis*, 4th ed. 2001, §14: `f₀` 6 for a tapered roller bearing in an oil bath, 2 to 3 for a cylindrical one).
//!   Thick oil sheared at a bearing's inlet warms and thins itself, which takes `1 / (1 + 1.84 × 10⁻⁹ (n d)^1.28 ν^0.64)` of it (SKF, *Rolling
//!   bearings*, the frictional moment's inlet shear heating factor). This is most of a frosty gearbox's drag.
//! - **Teeth.** The mesh's loss goes with what it carries ([`MeshLoss`]). Splash is their only oil: once the level is
//!   under the lowest wheel they run dry, at some six times the friction (steel on steel at 0.3 for a film's 0.05). A case
//!   whose [`Inners`] are told keeps their heat apart from its oil's, and dry they scuff, bind and seize.
//!
//! The drag is solved implicitly, as a drive's damping `τ/ω` at the step's start: it can stop a shaft and never turn one.

use kn_units::{CubicMeters, Joules, Kelvin, Meters, NewtonMeters, SquareMetersPerSecond, Watts};

use crate::gearbox::MeshLoss;
use crate::line::{Driveline, Motion, Part, Plan, RowId, RowKind, Shaft, Solved};

mod dry;

pub use dry::{Inners, InnersSpec, Meets};

/// A mineral gear oil's density, kg/m³, and gravity, m/s².
const OIL: (f64, f64) = (880.0, 9.81);
/// The `ω R b / ν` at which the drag begins to leave its thick regime, and has.
const REGIMES: (f64, f64) = (6000.0, 9000.0);
/// How much more dry teeth lose than oiled ones.
const DRY: f64 = 6.0;
/// The sump's depth under the deepest wheel, for each metre that wheel is dipped.
const UNDER: f64 = 0.3;
/// The rate under which the drag falls straight to nothing, rad/s.
const CREEP: f64 = 1.0;

/// A toothed wheel that dips in the bath.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Dipped {
    /// Its pitch radius.
    pub radius: Meters,
    /// Its width.
    pub width: Meters,
    /// Its teeth.
    pub teeth: f64,
    /// How deep it dips with the bath full.
    pub depth: Meters,
    /// Its turns for each of the shaft's.
    pub turns: f64,
}

impl Dipped {
    /// The torque the oil of kinematic viscosity `nu` puts on it at its own rate `omega`, dipped `depth` deep in `volume` of it, N·m.
    fn churns(&self, omega: f64, depth: f64, nu: f64, volume: f64) -> f64 {
        let (r, b) = (self.radius.value(), self.width.value());
        let h = depth.min(r);
        if !(h > 0.0 && omega > 0.0 && nu > 0.0 && b > 0.0 && volume > 0.0) {
            return 0.0;
        }
        let (rho, g) = OIL;
        let d = 2.0 * r;
        let half = libm::acos(1.0 - h / r);
        // Two faces' segments, the rim, and both flanks of the teeth under (2.25 modules high, 20° of pressure).
        let tooth = 2.25 * d / self.teeth.max(1.0);
        let wet = r * r * (2.0 * half - libm::sin(2.0 * half))
            + d * b * half
            + 2.0 * self.teeth * half / core::f64::consts::PI * tooth * b / 0.94;
        let (froude, reynolds) = (omega * omega * r / g, omega * r * r / nu);
        let (dip, vessel) = (h / d, volume / (d * d * d));
        let thick = 1.366
            * libm::pow(dip, 0.45)
            * libm::pow(vessel, 0.1)
            * libm::pow(froude, -0.6)
            * libm::pow(reynolds, -0.21);
        let thin =
            3.644 * libm::pow(dip, 0.1) * libm::pow(vessel, -0.35) * libm::pow(froude, -0.88) * libm::pow(b / d, 0.85);
        let (low, high) = REGIMES;
        let across = ((omega * r * b / nu - low) / (high - low)).clamp(0.0, 1.0);
        0.5 * rho * omega * omega * r * r * r * wet * (thick + (thin - thick) * across)
    }
}

/// A rolling bearing that runs in the bath's oil.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rolling {
    /// Its mean diameter.
    pub mean: Meters,
    /// Palmgren's `f₀` for its kind and its oiling.
    pub oiling: f64,
    /// Its turns for each of the shaft's.
    pub turns: f64,
}

impl Rolling {
    /// A tapered roller bearing in an oil bath.
    #[must_use]
    pub const fn tapered(mean: Meters, turns: f64) -> Self {
        Self { mean, oiling: 6.0, turns }
    }

    /// The moment it takes at its own rate `omega` in oil of kinematic viscosity `nu`, N·m.
    fn takes(&self, omega: f64, nu: f64) -> f64 {
        let (thick, rpm, d) = (nu * 1e6, omega * 30.0 / core::f64::consts::PI, self.mean.value() * 1e3);
        let film = thick * rpm;
        let warmed = 1.0 + 1.84e-9 * libm::pow(rpm * d, 1.28) * libm::pow(thick, 0.64);
        1e-10 * self.oiling * d * d * d * if film < 2000.0 { 160.0 } else { libm::pow(film, 2.0 / 3.0) } / warmed
    }
}

/// A gear case's oil bath, on the shaft that turns its wheels, reacting on the case.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct OilBath {
    shaft: Shaft,
    wheels: Vec<Dipped>,
    bearings: Vec<Rolling>,
    volume: CubicMeters,
    /// How full it is, 0 to 1.
    fill: f64,
    viscosity: SquareMetersPerSecond,
    mesh: MeshLoss,
    /// What its teeth carried over the last step, as a torque on the shaft.
    carried: f64,
    damping: f64,
    start: f64,
    torque: f64,
    power: f64,
    heat: f64,
    /// What stands inside it, the row its bearings hold the shaft by, its case's temperature, K, and the heat that it was given, J.
    inners: Option<(Inners, RowId, f64, f64)>,
}

impl OilBath {
    /// A bath of `volume` of oil at `viscosity` round `wheels` and `bearings` turned by `shaft`, whose teeth carry at `efficiency` (1 for none lost).
    pub fn new(
        line: &mut Driveline,
        shaft: Shaft,
        (wheels, bearings): (Vec<Dipped>, Vec<Rolling>),
        (volume, viscosity): (CubicMeters, SquareMetersPerSecond),
        efficiency: f64,
    ) -> Self {
        let mesh = MeshLoss::new(line, shaft, efficiency);
        Self {
            shaft,
            wheels,
            bearings,
            volume,
            fill: 1.0,
            viscosity,
            mesh,
            carried: 0.0,
            damping: 0.0,
            start: 0.0,
            torque: 0.0,
            power: 0.0,
            heat: 0.0,
            inners: None,
        }
    }

    /// The same bath round `spec`'s shafts and wheels, that start at `start`, keep their own heat and can run dry.
    #[must_use]
    pub fn holding(mut self, line: &mut Driveline, spec: InnersSpec, start: Kelvin) -> Self {
        let row = line.row((self.shaft, 1.0), None, RowKind::OPEN);
        self.inners = Some((Inners::new(spec, start), row, start.value(), 0.0));
        self
    }

    /// What stands inside it, where it was told.
    #[must_use]
    pub fn inners(&self) -> Option<&Inners> {
        self.inners.as_ref().map(|i| &i.0)
    }

    /// Leaves all of it at `at`.
    pub fn soak(&mut self, at: Kelvin) {
        if let Some((inners, _, case, _)) = &mut self.inners {
            inners.soak(at);
            *case = at.value();
        }
    }

    /// Puts new ones inside, at its case's temperature.
    pub fn renew(&mut self) {
        if let Some((inners, _, case, _)) = &mut self.inners {
            *inners = Inners::new(*inners.spec(), Kelvin::new(*case).unwrap_or(Kelvin::STANDARD_AMBIENT));
        }
    }

    /// Tells it its case's temperature from the next step.
    pub fn cased(&mut self, at: Kelvin) {
        if let Some((_, _, case, _)) = &mut self.inners {
            *case = at.value();
        }
    }

    /// The heat its case and its oil were given since it was built: all it made, where nothing inside keeps any.
    #[must_use]
    pub fn heat_given(&self) -> Joules {
        Joules::new(self.inners.as_ref().map_or(self.heat, |i| i.3))
    }

    /// Tells it its oil's viscosity from the next step.
    pub const fn thickness(&mut self, viscosity: SquareMetersPerSecond) {
        self.viscosity = viscosity;
    }

    /// Fills it to `share` of its oil, 0 to 1.
    pub const fn fill(&mut self, share: f64) {
        self.fill = if share.is_nan() { 0.0 } else { share.clamp(0.0, 1.0) };
    }

    /// How full it is.
    #[must_use]
    pub const fn filled(&self) -> f64 {
        self.fill
    }

    /// Tells it what its teeth carried over the last step, as a torque on its shaft (nothing for a direct gear).
    pub const fn carries(&mut self, torque: NewtonMeters) {
        self.carried = torque.value();
    }

    /// Whether its teeth get no oil: its level is under every wheel.
    #[must_use]
    pub fn dry(&self) -> bool {
        self.wheels.iter().all(|w| self.depth(w) <= 0.0)
    }

    /// Where its level stands over a full bath's: at most nothing.
    #[must_use]
    pub fn level(&self) -> Meters {
        let deepest = self.wheels.iter().fold(0.0, |d: f64, w| d.max(w.depth.value()));
        Meters::new((self.fill - 1.0) * (1.0 + UNDER) * deepest)
    }

    /// How deep a wheel dips now, m.
    fn depth(&self, wheel: &Dipped) -> f64 {
        wheel.depth.value() + self.level().value()
    }

    /// The torque its oil and its bearings would take from the shaft at `rate` rad/s either way, N·m; the teeth's loss is besides.
    #[must_use]
    pub fn drags(&self, rate: f64) -> NewtonMeters {
        let nu = self.viscosity.value();
        let volume = self.volume.value() * self.fill;
        let wheels: f64 = self
            .wheels
            .iter()
            .map(|w| w.turns.abs() * w.churns((rate * w.turns).abs(), self.depth(w), nu, volume))
            .sum();
        let bearings: f64 = self.bearings.iter().map(|b| b.turns.abs() * b.takes((rate * b.turns).abs(), nu)).sum();
        NewtonMeters::new(wheels + bearings)
    }

    /// The torque its oil and bearings took over the last step, against the rotation.
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// The heat the whole case made over the last step.
    #[must_use]
    pub const fn heat_rate(&self) -> Watts {
        Watts::new(self.power)
    }

    /// The heat it has made since it was built.
    #[must_use]
    pub const fn heat_made(&self) -> Joules {
        Joules::new(self.heat)
    }
}

impl Part for OilBath {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        let w = motion.rate(self.shaft);
        let fast = w.abs().max(CREEP);
        self.start = w;
        self.damping = self.drags(fast).value() / fast;
        plan.drive(self.shaft, 0.0, self.damping);
        let friction = match &self.inners {
            Some((inners, row, _, _)) => {
                plan.set(*row, RowKind::friction(inners.grips()));
                inners.friction()
            }
            None if self.dry() => DRY,
            None => 1.0,
        };
        self.mesh.prepare(plan, friction * self.carried, w);
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        let w = motion.rate(self.shaft);
        let mean = 0.5 * (self.start + w);
        self.torque = -self.damping * w;
        let teeth = self.mesh.force(solved);
        let grip = self.inners.as_ref().map_or(0.0, |i| solved.force(i.1));
        self.power = -(self.torque + teeth + grip) * mean;
        self.heat += self.power * motion.step();
        let (dry, dt) = (self.dry(), motion.step());
        if let Some((inners, _, case, given)) = &mut self.inners {
            *given += dt * inners.step((self.carried, w, self.power), (*case, dry), dt);
        }
    }

    fn heat(&self) -> f64 {
        self.heat
    }
}

#[cfg(test)]
mod tests;
