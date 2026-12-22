//! Ice on a wing's leading edge: how fast it grows and what it does to the section (§2.6).
//!
//! - **Collection:** the stagnation collection efficiency of a cylinder of the leading edge's radius, Langmuir &
//!   Blodgett's fit `β₀ = 1.40 (K − 1/8)^0.84 / (1 + 1.40 (K − 1/8)^0.84)` on the inertia parameter
//!   `K = ρ_w d² V / (18 μ r)` (Langmuir & Blodgett, *A mathematical investigation of water droplet trajectories*,
//!   AAF TR 5418, 1946; taken with `K₀ = K`, the range parameter at 1).
//! - **Growth:** `dt/dt = β₀ LWC V / ρ_ice − r_deice` while the surface's recovery temperature `T (1 + 0.175 M²)` is
//!   below freezing and there is liquid water (Bragg, NASA CR-165599, 1982; FAA AC 20-73A); glaze ice
//!   (917 kg/m³) above −10 °C, rime (600 kg/m³) below.
//! - **Melting:** over a surface whose recovery temperature is above freezing, the ice melts by the heat the air brings
//!   to the leading edge's stagnation line, `h (T_rec − 273.15) / (ρ_ice L_f)`, with `h` a cylinder's of the edge's
//!   diameter, `Nu_D = 1.14 Re_D^½ Pr^0.4` (Incropera & DeWitt, *Fundamentals of Heat and Mass Transfer*, ch. 7).
//! - **What it does:** `ΔC_d0 / C_d0 = 2.5 s` and `Δc_l,max / c_l,max = −0.35 s` (so the stall comes sooner too),
//!   with `s = min(1, (t/c ÷ 0.035)^0.8)`: §2.6's `(t/c)^0.8` growth, its +250 % and −35 % limits, and a saturation
//!   thickness of 3.5 % of the chord chosen so ten minutes of glaze at AERO-10's conditions lands in the bands of
//!   iced-airfoil measurements that §7.1 quotes (Bragg 1982; Bragg, Broeren & Blumenthal, *Iced-airfoil
//!   aerodynamics*, Prog. Aerosp. Sci. 41, 2005). The 3.5 % is a fit, not a measurement.

use kn_math::det;
use kn_units::{Kelvin, KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalSeconds, Seconds};

use crate::Section;

/// Liquid water's density, kg/m³.
const WATER: f64 = 1000.0;
/// Glaze ice's density, kg/m³.
const GLAZE: f64 = 917.0;
/// Rime ice's density, kg/m³.
const RIME: f64 = 600.0;
/// Below this temperature ice forms as rime, K (−10 °C).
const RIME_BELOW: f64 = 263.15;
/// Water freezes below this, K.
const FREEZING: f64 = 273.15;
/// Ice's latent heat of fusion, J/kg.
const FUSION: f64 = 334_000.0;
/// Air's conductivity, W/(m·K), and Prandtl number, just above freezing.
const AIR: (f64, f64) = (0.0243, 0.71);
/// The thickness over chord at which the ice's effect on the section stops growing.
const SATURATION: f64 = 0.035;
/// The largest rise in profile drag, as a fraction of the clean value (+250 %).
const DRAG_RISE: f64 = 2.5;
/// The largest fall in the highest lift, as a fraction of the clean value (−35 %).
const LIFT_FALL: f64 = 0.35;

/// The icing conditions a surface flies through (from the air query).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Icing {
    /// Liquid water content.
    pub water: KilogramsPerCubicMeter,
    /// Median volumetric droplet diameter.
    pub droplet: Meters,
    /// Static temperature.
    pub temperature: Kelvin,
    /// The air's dynamic viscosity.
    pub viscosity: PascalSeconds,
    /// The air's density.
    pub density: KilogramsPerCubicMeter,
}

impl Icing {
    /// A surface's temperature in it at Mach `mach`, by the air's recovery: `T (1 + 0.175 M²)`.
    #[must_use]
    pub fn recovery(&self, mach: f64) -> Kelvin {
        self.temperature + kn_units::DeltaKelvin::new(self.temperature.value() * 0.175 * mach * mach)
    }
}

/// A leading edge's shape as the ice sees it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LeadingEdge {
    /// Its radius (`1.1019 (t/c)² c` for a four-digit NACA section, Abbott & von Doenhoff §6.4).
    pub radius: Meters,
    /// Its frontal height, the section's thickness, over which the ice's mass spreads.
    pub height: Meters,
}

impl LeadingEdge {
    /// The leading edge of a section `thickness` thick over its `chord`.
    #[must_use]
    pub fn of(thickness: f64, chord: Meters) -> Self {
        Self { radius: chord * (1.1019 * thickness * thickness), height: chord * thickness }
    }
}

/// The ice on one strip's leading edge.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Ice {
    /// Thickness at the leading edge.
    pub thickness: Meters,
    /// Mass per metre of span, kg/m (the ice's weight on the body).
    pub mass: f64,
}

impl Ice {
    /// Grows (or, with de-icing, sheds) the ice on `edge` for `dt` at airspeed `speed` and Mach `mach`, with
    /// de-icing removing `deice`.
    pub fn grow(
        &mut self,
        icing: &Icing,
        edge: LeadingEdge,
        speed: MetersPerSecond,
        mach: f64,
        deice: MetersPerSecond,
        dt: Seconds,
    ) {
        let t = icing.temperature.value();
        let recovery = icing.recovery(mach).value();
        let water = icing.water.value();
        let rate = if recovery >= FREEZING {
            -melting(icing, speed.value(), edge.radius.value()) * (recovery - FREEZING)
        } else if water > 0.0 {
            let beta = collection(icing, speed.value(), edge.radius.value());
            let density = if t < RIME_BELOW { RIME } else { GLAZE };
            beta * water * speed.value() / density
        } else {
            0.0
        };
        let before = self.thickness.value();
        let after = det::max(before + (rate - deice.value()) * dt.value(), 0.0);
        let density = if t < RIME_BELOW { RIME } else { GLAZE };
        self.mass = if after < before {
            self.mass * after / before
        } else {
            self.mass + (after - before) * edge.height.value() * density
        };
        self.thickness = Meters::new(after);
    }

    /// The section as this ice leaves it on a chord of `chord`.
    #[must_use]
    pub fn applied(&self, section: Section, chord: Meters) -> Section {
        let ratio = self.thickness.value() / chord.value().max(1e-9);
        if ratio <= 0.0 {
            return section;
        }
        let s = det::min(det::pow(ratio / SATURATION, 0.8), 1.0);
        Section {
            drag_min: section.drag_min * (1.0 + DRAG_RISE * s),
            lift_max: section.lift_max * (1.0 - LIFT_FALL * s),
            lift_min: section.lift_min * (1.0 - LIFT_FALL * s),
            ..section
        }
    }
}

/// Langmuir & Blodgett's stagnation collection efficiency for a leading edge of radius `edge` at `speed`.
fn collection(icing: &Icing, speed: f64, edge: f64) -> f64 {
    let d = icing.droplet.value();
    let k = WATER * d * d * speed / (18.0 * icing.viscosity.value().max(1e-9) * edge.max(1e-6));
    let x = det::max(k - 0.125, 0.0);
    let p = 1.40 * det::pow(x, 0.84);
    p / (1.0 + p)
}

/// How fast the ice's front melts back for each kelvin its surface is over freezing, m/(s·K).
fn melting(icing: &Icing, speed: f64, edge: f64) -> f64 {
    let across = det::max(2.0 * edge, 1e-6);
    let reynolds = icing.density.value() * speed * across / icing.viscosity.value().max(1e-9);
    let nusselt = 1.14 * det::sqrt(reynolds) * det::pow(AIR.1, 0.4);
    nusselt * AIR.0 / across / (GLAZE * FUSION)
}

#[cfg(test)]
mod tests;
