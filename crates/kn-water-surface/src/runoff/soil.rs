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
//! - **Raindrops** loosen `K_i i q S_f` kg/(m² s) where rain falls at `i` and `q` of it runs off (the interrill part; Elliot &
//!   Flanagan, ASABE, 2023, eq. 2), `S_f = 1.05 − 0.85 e^(−4 sin θ)` on a slope of angle `θ` (Liebenow et al., *Transactions
//!   of the ASAE* 33, 1990). Every bit of run-off then comes with `K_i i S_f` kg of soil a cubic metre, which is what the
//!   drops keep in a thin flow, so no less than that is held while they fall. They do it through no more water than a
//!   drop's crater is deep, three drop diameters (Engel, 1966, in Kinnell, *SOIL Discussions*, 2016), less the deeper it is.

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
    /// Its interrill erodibility `K_i`, kg s/m⁴: how readily raindrops loosen it; zero for a kind they do not.
    pub drops: f64,
}

/// The median drop's diameter, m, in rain of `rain` m/s: half of the water is in larger ones. That is `3.67 / Λ` of
/// Marshall & Palmer's drops, `Λ = 4.1 R^−0.21` a millimetre with `R` in mm/h (*Journal of Meteorology* 5, 1948).
fn drop(rain: f64) -> f64 {
    3.67 / 4.1 * libm::pow(rain * 3.6e6, 0.21) * 1e-3
}

/// How deep raindrops in rain of `rain` m/s reach, m: three of their diameters, and no deeper than a decimetre, which no rain's are.
pub(super) fn reach(rain: f64) -> f64 {
    if rain > 0.0 { (3.0 * drop(rain)).min(0.1) } else { 0.0 }
}

/// The soil raindrops keep hanging in water that is `share` as deep as they [`reach`] over `soil`, on a slope whose angle's sine is
/// `slope`, in rain of `rain` m/s: kg a m³.
pub(super) fn splashed(soil: Erodible, (rain, slope, share): (f64, f64, f64)) -> f64 {
    if rain <= 0.0 {
        return 0.0;
    }
    let steep = 1.05 - 0.85 * libm::exp(-4.0 * slope);
    soil.drops * rain * steep * (1.0 - share).max(0.0)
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

/// The flow over a cell.
#[derive(Clone, Copy, Debug)]
pub(super) struct Over {
    /// Its depth, m.
    pub(super) h: f64,
    /// The bed's shear, Pa.
    pub(super) shear: f64,
    /// The most soil it can carry, kg a m³ of it.
    holds: f64,
}

impl Over {
    /// Water `h` m deep going at `speed` m/s over a bed of roughness `n`.
    pub(super) fn of(h: f64, speed: f64, n: f64) -> Self {
        let shear = if h <= 0.0 || speed <= 0.0 {
            0.0
        } else {
            WATER * super::flow::G * (n * speed) * (n * speed) / libm::cbrt(h)
        };
        let q = h * speed;
        let holds = if q <= 0.0 { 0.0 } else { TRANSPORT * shear * libm::sqrt(shear) / q };
        Self { h, shear, holds }
    }

    /// The speed, squared, under which water of any depth that runs shears a bed of roughness `n` by less than `least` Pa, by the
    /// thinnest of it, a millimetre.
    pub(super) fn slow(least: f64, n: f64) -> f64 {
        let by_speed = WATER * super::flow::G * n * n / 0.0999;
        if by_speed > 0.0 { least / by_speed } else { 0.0 }
    }

    /// Whether it can take up more soil than the `load` kg a m³ it carries.
    pub(super) fn takes(&self, load: f64) -> bool {
        load < self.holds
    }

    /// What `soil` gives it over a second and a square metre, kg, while it carries `load` kg a m³; and no more than fills
    /// it over `dt`.
    pub(super) fn cuts(&self, soil: Erodible, load: f64, dt: f64) -> f64 {
        let (over, holds) = (self.shear - soil.critical, self.holds);
        if over <= 0.0 || load >= holds {
            return 0.0;
        }
        (soil.rill * over * (1.0 - load / holds)).min((holds - load) * self.h / dt)
    }

    /// What settles out of it a second and a square metre, kg, of a kind falling at `fall` that is `share` of its `load`
    /// kg a m³, `splashed` of which raindrops keep up.
    pub(super) fn drops(&self, fall: f64, (load, splashed): (f64, f64), share: f64) -> f64 {
        TURBULENCE * fall * (load - self.holds.max(splashed)).max(0.0) * share
    }
}
