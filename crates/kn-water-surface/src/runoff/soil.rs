//! Soil in the water: rill detachment, transport capacity and settling, as the Water Erosion Prediction Project has them
//! (Nearing et al., *Transactions of the ASAE* 32, 1989; Flanagan & Nearing, *USDA–WEPP Technical Documentation*, NSERL
//! Report 10, 1995, ch. 11):
//!
//! - **Bed shear** from Manning's equation, `τ = ρ g n² U² / h^(1/3)`.
//! - **Detachment** `K_r (τ − τ_c) (1 − G / T_c)` kg/(m² s) where the load `G` is under the capacity `T_c` and the shear
//!   over the soil's threshold.
//! - **Capacity** `T_c = k_t τ^1.5` kg/(m s) (Finkner et al., *Transactions of the ASAE* 32, 1989).
//! - **Settling** at each kind's fall speed on what the flow holds past its capacity, `β V_f (c − T_c / q)` with WEPP's
//!   `β = 0.5` for turbulent flow.

/// Kinds of soil the water can hold, by the caller's own index (the terrain's eight).
pub const KINDS: usize = 8;

/// Water's density, kg/m³, and its kinematic viscosity at 20 °C, m²/s.
const WATER: f64 = 998.2;
const VISCOSITY: f64 = 1.004e-6;
/// WEPP's turbulence factor on settling.
const TURBULENCE: f64 = 0.5;
/// The transport coefficient `k_t`, kg/(m s Pa^1.5): 9.2 g/s a rill per Pa^1.5, fitted (R² 0.97) by Bjorneberg et al. to
/// WEPP's rills on Portneuf silt loam at 7 to 35 L/min, over rills 0.10 m wide, the mean of Gilley et al.'s (1990)
/// `w = 1.13 Q^0.303` over those flows.
const TRANSPORT: f64 = 0.092;

/// How a kind of soil gives way to running water and settles out of it.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Erodible {
    /// Its rill erodibility `K_r`, s/m; zero for a kind water does not cut here.
    pub rill: f64,
    /// The shear it stands before it is cut, Pa.
    pub critical: f64,
    /// Its grains' or clods' fall speed in still water, m/s.
    pub fall: f64,
}

/// A grain's fall speed in still water, m/s, for its diameter in m and its material's density in kg/m³ (Ferguson &
/// Church, *Journal of Sedimentary Research* 74, 2004, natural grains: `C₁ = 18`, `C₂ = 1.0`).
#[must_use]
pub fn fall_speed(diameter: f64, density: f64) -> f64 {
    let r = (density - WATER) / WATER * super::flow::G;
    if r <= 0.0 || diameter <= 0.0 {
        return 0.0;
    }
    r * diameter * diameter / (18.0 * VISCOSITY + libm::sqrt(0.75 * r * diameter * diameter * diameter))
}

/// Soil the water moved in a tick at one cell.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Moved {
    /// The cell, by its index in the window.
    pub cell: usize,
    /// The kind.
    pub kind: usize,
    /// Its ticks: laid on the ground where positive, taken from it where negative.
    pub ticks: i64,
}

/// The flow over a cell: its depth, m, and speed, m/s.
#[derive(Clone, Copy, Debug)]
pub(super) struct Over {
    pub(super) h: f64,
    pub(super) speed: f64,
    pub(super) n: f64,
}

impl Over {
    /// The bed's shear, Pa.
    pub(super) fn shear(&self) -> f64 {
        if self.h <= 0.0 {
            return 0.0;
        }
        WATER * super::flow::G * (self.n * self.speed) * (self.n * self.speed) / libm::cbrt(self.h)
    }

    /// The most soil it can carry, kg a m³ of it.
    fn holds(&self) -> f64 {
        let q = self.h * self.speed;
        if q <= 0.0 { 0.0 } else { TRANSPORT * self.shear() * libm::sqrt(self.shear()) / q }
    }

    /// What `soil` gives it over a second and a square metre, kg, while it carries `load` kg a m³; and no more than fills
    /// it over `dt`.
    pub(super) fn cuts(&self, soil: Erodible, load: f64, dt: f64) -> f64 {
        let (over, holds) = (self.shear() - soil.critical, self.holds());
        if over <= 0.0 || load >= holds {
            return 0.0;
        }
        (soil.rill * over * (1.0 - load / holds)).min((holds - load) * self.h / dt)
    }

    /// What settles out of it a second and a square metre, kg, of a kind falling at `fall` that is `share` of its `load`
    /// kg a m³.
    pub(super) fn drops(&self, fall: f64, load: f64, share: f64) -> f64 {
        TURBULENCE * fall * (load - self.holds()).max(0.0) * share
    }
}
