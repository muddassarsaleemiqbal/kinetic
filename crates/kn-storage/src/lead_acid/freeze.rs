//! A lead-acid cell's electrolyte freezing: its acid's specific gravity falls with its charge, and so does its
//! freezing point. A flat battery left out in a frost freezes solid (Linden & Reddy, *Handbook of Batteries*, 3rd
//! ed., §23.3): it carries no current until it thaws.

/// Specific gravity at full charge and at empty, linear in the charge between (Linden & Reddy §23.3).
const SG_FULL: f64 = 1.28;
const SG_EMPTY: f64 = 1.10;

/// The freezing point of sulphuric acid electrolyte against its specific gravity, `(SG, °C)`. An estimate: the shape
/// of the handbooks' tables, not checked against one (`docs/decisions.md` §184); the US Army's cold regions laboratory has about −10 °C at 1.10
/// (Diemand, *Cold Regions Technical Digest* 91-4, 1991).
const FREEZING: [(f64, f64); 6] =
    [(1.00, 0.0), (1.10, -7.8), (1.15, -15.0), (1.20, -27.0), (1.25, -52.0), (1.28, -68.0)];

/// How far above its freezing point frozen electrolyte must warm before it is liquid again, K (an estimate standing
/// in for the latent heat).
pub const THAW_MARGIN: f64 = 2.0;

/// The specific gravity at state of charge `z`.
#[must_use]
pub fn specific_gravity(z: f64) -> f64 {
    SG_EMPTY + (SG_FULL - SG_EMPTY) * kn_math::det::clamp(z, 0.0, 1.0)
}

/// The freezing point at state of charge `z`, K.
#[must_use]
pub fn freezing_point(z: f64) -> f64 {
    let sg = specific_gravity(z);
    let mut last = (1.0, 0.0);
    for &(g, c) in &FREEZING {
        if sg <= g {
            let (g0, c0) = last;
            let f = if g > g0 { (sg - g0) / (g - g0) } else { 1.0 };
            return 273.15 + c0 + f * (c - c0);
        }
        last = (g, c);
    }
    273.15 + last.1
}

/// The share of its water frozen at state of charge `z` and temperature `t` (K): water freezes out until what is left is strong enough
/// to be liquid there, the acid's strength going with its specific gravity over water's.
#[must_use]
pub fn ice(z: f64, t: f64) -> f64 {
    let c = t - 273.15;
    let mut last = (1.0, 0.0);
    let mut liquid = None;
    for &(g, at) in &FREEZING {
        if liquid.is_none() && c >= at {
            let (g0, c0) = last;
            let f = if at < c0 { (c0 - c) / (c0 - at) } else { 1.0 };
            liquid = Some(g0 + kn_math::det::clamp(f, 0.0, 1.0) * (g - g0));
        }
        last = (g, at);
    }
    // Colder than the strongest acid here freezes, it is ice throughout.
    liquid.map_or(1.0, |g| kn_math::det::max(1.0 - (specific_gravity(z) - 1.0) / kn_math::det::max(g - 1.0, 1e-9), 0.0))
}
