//! The gas over a pool fire and the heat it throws (`damage-wear-impacts.md` §7.2).
//!
//! Heskestad's correlations (SFPE *Handbook of Fire Protection Engineering*, 5th ed. 2016, ch. 13), with `Q̇` in kW
//! and lengths in metres, over a pool of diameter `D`:
//!
//! ```text
//! flame height       L  = 0.235 Q̇^(2/5) − 1.02 D
//! virtual origin     z₀ = 0.083 Q̇^(2/5) − 1.02 D
//! centreline excess  ΔT₀ = 9.1 (T∞ / (g c_p² ρ∞²))^(1/3) Q̇_c^(2/3) (z − z₀)^(−5/3)
//! ```
//!
//! with `Q̇_c` the convective part, `(1 − χ_r) Q̇`, and ambient air at 20 °C (c_p 1.0 kJ/(kg·K), ρ∞ 1.2 kg/m³). Inside
//! the continuous flame the plume law runs away; the gas there is taken at the flame's own excess, about 900 K.
//!
//! A part near the fire takes Modak's point source (Modak 1977; SFPE ch. 66): `q″ = χ_r Q̇ cos θ / (4π R²)`, the
//! radiant part of the heat spread over a sphere through the part, times how squarely the part faces it.

use core::f64::consts::PI;

use kn_math::{DVec3, det};
use kn_net_core::{Handle, Network, Node};
use kn_net_heat::HeatSource;
use kn_units::{Kelvin, Watts};

/// The radiant part of a hydrocarbon pool fire's heat, `χ_r` (§7.2: 0.30–0.35).
pub const RADIANT: f64 = 0.30;
/// The continuous flame's excess temperature over ambient, K.
pub const FLAME_EXCESS: f64 = 900.0;
/// Ambient air, K.
const AMBIENT: f64 = 293.15;

/// A pool fire's plume.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Plume {
    /// The fire's heat release.
    pub heat: Watts,
    /// The pool's diameter, m.
    pub diameter: f64,
}

impl Plume {
    /// `Q̇^(2/5)` in kW.
    fn power(&self) -> f64 {
        det::pow((self.heat.value() / 1e3).max(0.0), 0.4)
    }

    /// The mean flame height, m (0 for no fire).
    #[must_use]
    pub fn flame_height(&self) -> f64 {
        (0.235 * self.power() - 1.02 * self.diameter).max(0.0)
    }

    /// The plume's virtual origin, m above the pool.
    #[must_use]
    pub fn origin(&self) -> f64 {
        0.083 * self.power() - 1.02 * self.diameter
    }

    /// The gas on the plume's centreline `height` m above the pool.
    #[must_use]
    pub fn gas(&self, height: f64) -> Kelvin {
        let q = self.heat.value() / 1e3;
        if q <= 0.0 {
            return Kelvin::STANDARD_AMBIENT;
        }
        let coefficient = 9.1 * det::pow(AMBIENT / (9.81 * 1.0 * 1.0 * 1.2 * 1.2), 1.0 / 3.0);
        let above = height - self.origin();
        let excess = if height <= self.flame_height() || above <= 0.0 {
            FLAME_EXCESS
        } else {
            (coefficient * det::pow((1.0 - RADIANT) * q, 2.0 / 3.0) * det::pow(above, -5.0 / 3.0)).min(FLAME_EXCESS)
        };
        Kelvin::new(AMBIENT + excess).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }
}

/// Modak's radiant flux on a surface at `to` facing along `facing` (unit) from a fire of `heat` at `from`, W/m².
#[must_use]
pub fn radiant_flux(heat: Watts, from: DVec3, to: DVec3, facing: DVec3) -> f64 {
    let ray = from - to;
    let r2 = ray.length_squared();
    if r2 <= 0.0 {
        return 0.0;
    }
    let cos = (ray.dot(facing) / det::sqrt(r2)).max(0.0);
    RADIANT * heat.value().max(0.0) * cos / (4.0 * PI * r2)
}

/// A part near a fire: its surface, and the heat source the fire drives on its node.
#[derive(Clone, Copy, Debug)]
pub struct Exposed {
    /// Where its surface is, world.
    pub at: DVec3,
    /// Which way it faces, world, unit.
    pub facing: DVec3,
    /// The area it shows the fire, m².
    pub area: f64,
    /// How much of the radiation falling on it it takes in.
    pub absorptivity: f64,
    /// Its heat source.
    source: Handle<HeatSource>,
}

impl Exposed {
    /// A part on `node` of `net`, with its heat source, cold.
    pub fn new(net: &mut Network<f64>, node: Node, at: DVec3, facing: DVec3, area: f64, absorptivity: f64) -> Self {
        let source = net.add(HeatSource::new(node));
        Self { at, facing, area, absorptivity, source }
    }

    /// Sets the heat it takes from a fire of `heat` at `fire`, and gives it.
    pub fn expose(&self, net: &mut Network<f64>, heat: Watts, fire: DVec3) -> Watts {
        let power = Watts::new(radiant_flux(heat, fire, self.at, self.facing) * self.area * self.absorptivity);
        if let Some(s) = net.get_mut(self.source) {
            s.power = power;
        }
        power
    }
}

#[cfg(test)]
mod tests;
