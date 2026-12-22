//! The steam an exhaust shows in cold or damp air. Burning makes more water than fuel, and it leaves as clear vapour; as the hot
//! gas mixes with the air outside it cools faster than it dries, and between two dilutions the mix can hold no more vapour than
//! it has, so the rest is drops.
//!
//! With `s` the share of exhaust in the mix, its temperature and its water both go straight from the air's to the exhaust's (the
//! mixing line of condensation trails: Schumann, *Meteorologische Zeitschrift* 5, 1996), while what it can hold curves up with
//! the temperature (Alduchov and Eskridge, *Journal of Applied Meteorology* 35, 1996). The surplus is so one hump along `s`:
//!
//! ```text
//! T = Tₐ + s (Tₑ − Tₐ),   w = wₐ + s (wₑ − wₐ),   drops where w > w_s(T)
//! ```
//!
//! What condenses warms the mix by its latent heat, which holds back about half of it. A jet mixes with the air as it goes, taking in
//! `0.32 (x / d) √(ρₐ / ρₑ)` times its own mass by `x` bores out (Ricou and Spalding, *Journal of Fluid Mechanics* 11, 1961), which
//! turns the two dilutions into where the steam starts and ends. Wind across the mouth, which tears it up sooner, is left out.

use kn_math::det;

use super::mouth::Outside;
use crate::gas::R;

/// Water's latent heat at 0 to 20 °C, J/kg, and the mix's specific heat, J/(kg·K).
const LATENT: f64 = 2.48e6;
const HEAT: f64 = 1_010.0;
/// The mass of a mole of water over one of air.
const LIGHTER: f64 = 0.622;
/// Ricou and Spalding's entrainment.
const DRAWS: f64 = 0.32;

/// The steam of an exhaust.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Steam {
    /// Where it starts and where the last of it dries up, m from the mouth.
    pub reach: [f64; 2],
    /// The most water in drops there is on the way, kg/m³ of the mix.
    pub drops: f64,
}

/// The vapour that air at `t` K and `pressure` holds at most, kg/kg.
fn holds(t: f64, pressure: f64) -> f64 {
    let c = t - 273.15;
    let p = 610.94 * det::exp(17.625 * c / (c + 243.04).max(1.0));
    if p < 0.9 * pressure { LIGHTER * p / (pressure - p) } else { LIGHTER * 9.0 }
}

/// The vapour in the air outside, kg/kg.
#[must_use]
pub fn vapour(air: &Outside) -> f64 {
    air.humidity.clamp(0.0, 1.0) * holds(air.temperature, air.pressure)
}

impl Steam {
    /// The steam of gas at `(T, K; vapour, kg/kg; density, kg/m³)` out of a `bore`, m, into `air`; none if none shows.
    #[must_use]
    pub fn of((hot, wet, density): (f64, f64, f64), bore: f64, air: &Outside) -> Option<Self> {
        let (cold, damp) = (air.temperature, vapour(air));
        let mix = |s: f64| (cold + s * (hot - cold), damp + s * (wet - damp));
        let over = |s: f64| {
            let (t, w) = mix(s);
            w - holds(t, air.pressure)
        };
        // The surplus is concave along the line: its top by thirds, then an edge either side by halves.
        let (mut low, mut high) = (0.0, 1.0);
        for _ in 0..60 {
            let (a, b) = (low + (high - low) / 3.0, high - (high - low) / 3.0);
            if over(a) < over(b) { low = a } else { high = b }
        }
        let top = 0.5 * (low + high);
        if over(top) <= 0.0 {
            return None;
        }
        let edge = |dry: f64| {
            let (mut dry, mut wet) = (dry, top);
            for _ in 0..50 {
                let s = 0.5 * (dry + wet);
                if over(s) > 0.0 { wet = s } else { dry = s }
            }
            0.5 * (dry + wet)
        };
        // Drops warm the mix until it holds what is left.
        let (t, w) = mix(top);
        let (mut none, mut all) = (0.0, over(top));
        for _ in 0..50 {
            let drops = 0.5 * (none + all);
            if w - drops > holds(t + LATENT * drops / HEAT, air.pressure) { none = drops } else { all = drops }
        }
        let thick = air.pressure / (R * cold);
        let out = |s: f64| (1.0 / s.max(1e-4) - 1.0) * bore * det::sqrt(density / thick) / DRAWS;
        Some(Self { reach: [out(edge(1.0)), out(edge(0.0))], drops: 0.5 * (none + all) * air.pressure / (R * t) })
    }
}
