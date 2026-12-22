//! Frost and the peat mat (`terrain.md` §3.2, §3.6).

use kn_units::{Kelvin, KilogramsPerCubicMeter, Meters, NewtonsPerMeter, Pascals, Seconds, SquareMeters};

/// Water's latent heat of fusion at 0 °C: 333.55 kJ/kg (*CRC Handbook of Chemistry and Physics*, "Enthalpy of
/// fusion"; Andersland & Ladanyi, *Frozen Ground Engineering*, 2nd ed., 2004, ch. 2, use 333.7 kJ/kg).
pub const LATENT_HEAT_OF_FUSION: f64 = 333_550.0;

/// Water's density at 0 °C: 999.84 kg/m³ (Kell, "Density, thermal expansivity, and compressibility of liquid water
/// from 0° to 150 °C", *J. Chem. Eng. Data* 20(1), 1975).
pub const WATER_DENSITY: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(999.84);

/// The melting point of ice at one atmosphere.
pub const MELTING_POINT: Kelvin = match Kelvin::new(273.15) {
    Some(k) => k,
    None => Kelvin::ABSOLUTE_ZERO,
};

/// The smallest frost depth the step divides by: 2 cm (`terrain.md` §3.6), so the first frost of a season does not
/// divide by zero.
const SMALLEST_FROST: f64 = 0.02;

/// The frost depth after a step `dt` of air at `air` over frozen ground `depth` deep, by Stefan's equation in its
/// step form (Stefan 1891; Andersland & Ladanyi 2004, §2.5; `terrain.md` §3.6):
///
/// ```text
/// Δz_f = k (T_m − T_air) Δt / (L_f ρ_w θ_w max(z_f, 0.02 m))
/// ```
///
/// with `k` the frozen soil's thermal conductivity in W/(m·K) and `θ_w` its volumetric water content. Its exact
/// solution from `z₀` is `z² = z₀² + 2 k ΔT t / (L_f ρ_w θ_w)`. Above the melting point, or for dry soil, the depth
/// is left as it is: the thaw, which works down from the surface, is the weather's (plan 1.30).
#[must_use]
pub fn frost_advance(depth: Meters, air: Kelvin, conductivity: f64, water: f64, dt: Seconds) -> Meters {
    front_advance(depth, MELTING_POINT.value() - air.value(), conductivity, water, dt)
}

/// [`frost_advance`]'s step for a front `depth` deep with the surface `degrees` K past freezing on its own side of it: frost going down, or a thaw
/// coming after it.
#[must_use]
pub fn front_advance(depth: Meters, degrees: f64, conductivity: f64, water: f64, dt: Seconds) -> Meters {
    let below = degrees;
    let z = depth.value().max(0.0);
    let store = LATENT_HEAT_OF_FUSION * WATER_DENSITY.value() * water * z.max(SMALLEST_FROST);
    if below <= 0.0 || water <= 0.0 || conductivity <= 0.0 || dt.value() <= 0.0 || store <= 0.0 {
        return Meters::new(z);
    }
    Meters::new(z + conductivity * below * dt.value() / store)
}

/// How deep a bog's living root mat reaches (`terrain.md` §3.2): 0.2 m, within the 10 to 30 cm of the top peat layers
/// that rise and fall with the water table.
pub const MAT_DEPTH: Meters = Meters::new(0.2);

/// How much of peat's cohesion the mat's roots give it: what is left once it is torn, the middle of the design's 60 to
/// 80 % loss.
pub const TORN_MAT: f64 = 0.3;

/// The pressure a peat's root mat bears before it tears (Wong 2008, §2.2.3; Radforth's muskeg studies): its
/// punching strength per unit of edge `m_m` (2–6 kN/m) times the footing's perimeter over its area.
#[must_use]
pub fn mat_capacity(strength: NewtonsPerMeter, perimeter: Meters, area: SquareMeters) -> Pascals {
    let a = area.value();
    if a > 0.0 { Pascals::new(strength.value() * perimeter.value() / a) } else { Pascals::new(0.0) }
}
