//! The air an engine breathes, sampled at its intake's mouth (`machines.md` §2.2, phase 1; `consistency.md` §2's
//! `AtmoQuery` row): the atmosphere's static state at the mouth from `kn-atmo`'s one query, plus the ram of the air
//! the mouth meets as the machine moves through the wind.
//!
//! - **Static air:** `sample_atmo` at the mouth's world position (ISO 2533 under the day's offsets, moist air), with
//!   the ground under it filled by the caller as `kn-atmo` asks.
//! - **Ram:** the air's velocity relative to the mouth, `u = v_wind − v_mouth`; its part flowing into the mouth,
//!   `u_n = −u · n` with `n` the mouth's outward normal, raises the pressure the engine sees by the recovered share
//!   `η` of its dynamic pressure, `Δp = η ½ ρ u_n²` (Bernoulli; a pitot recovers all of it, `η` = 1), and the
//!   temperature by its stagnation rise `u_n² / 2c_p` (the steady-flow energy equation). Air flowing past or away
//!   from the mouth adds nothing: a mouth facing aft sees the static air. Compressibility is left out: under 70 m/s
//!   (Mach 0.2) the incompressible `½ ρ u²` is within 1 % of the isentropic rise.
//!
//! It reads and allocates nothing beyond the query.

use kn_atmo::wind::Orography;
use kn_atmo::{Air, AtmoQuery, sample_atmo, saturation_pressure};
use kn_engine::engine::Inputs;
use kn_math::DVec3;
use kn_units::{DeltaKelvin, Kelvin, KilogramsPerCubicMeter, Meters, Pascals, Seconds};

/// Dry air's specific heat at constant pressure, J/(kg·K) (ISO 2533's `R/(1 − 1/κ)`, 287.05 × 3.5).
const CP_AIR: f64 = 1004.685;

/// An engine's intake mouth in the world.
#[derive(Clone, Copy, Debug)]
pub struct IntakeMouth {
    /// Its position (y up, mean sea level 0).
    pub pos: DVec3,
    /// Its outward normal, unit length: the way it opens.
    pub facing: DVec3,
    /// Its velocity through the world (the body it sits on, at the mouth).
    pub velocity: DVec3,
    /// The share of the inflowing air's dynamic pressure it recovers, `[0, 1]`: 1 for a pitot-like scoop facing
    /// into the flow, about 0 for a mouth behind a filter box that wastes it.
    pub recovery: f64,
    /// The ground's elevation under it.
    pub terrain_y: Meters,
    /// The ground's shape for the wind there.
    pub orography: Orography,
}

impl IntakeMouth {
    /// A mouth at rest at `pos`, facing `facing`, over flat ground at `terrain_y`, recovering nothing of a ram.
    #[must_use]
    pub fn still(pos: DVec3, facing: DVec3, terrain_y: Meters) -> Self {
        Self { pos, facing, velocity: DVec3::ZERO, recovery: 0.0, terrain_y, orography: Orography::FLAT }
    }
}

/// The air at the mouth, as the engine takes it in.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct IntakeAir {
    /// Static pressure there.
    pub static_pressure: Pascals,
    /// Pressure the engine sees: the static plus the recovered ram.
    pub pressure: Pascals,
    /// Temperature the engine sees: the static plus the ram's stagnation rise.
    pub temperature: Kelvin,
    /// The moist air's density there (static).
    pub density: KilogramsPerCubicMeter,
    /// Relative humidity, 0 to 1.
    pub humidity: f64,
    /// The share of the pressure that is water vapour's: air that cannot burn.
    pub vapour: f64,
    /// The speed of the air flowing into the mouth, m/s (zero when it flows past or away).
    pub inflow: f64,
    /// Supercooled water in the air there (icing), kg/m³.
    pub water: KilogramsPerCubicMeter,
}

impl IntakeAir {
    /// Puts it into an engine's step inputs as the ambient the engine breathes.
    pub fn apply(&self, inputs: &mut Inputs) {
        inputs.p_ambient = self.pressure.value();
        inputs.t_ambient = self.temperature.value();
        inputs.vapour = self.vapour;
    }
}

/// The air at `mouth` at time `now`, in the region's `air`.
#[must_use]
pub fn intake_air(air: &Air<'_>, mouth: &IntakeMouth, now: Seconds) -> IntakeAir {
    let query = AtmoQuery {
        pos: mouth.pos,
        terrain_y: mouth.terrain_y,
        orography: mouth.orography,
        char_span: Meters::ZERO,
        exclude_emitter: None,
    };
    let s = sample_atmo(air, &query, now);
    let relative = s.wind_vel - mouth.velocity;
    let length = kn_math::det::sqrt(mouth.facing.dot(mouth.facing));
    let normal = if length > 0.0 { mouth.facing / length } else { DVec3::ZERO };
    let inflow = kn_math::det::max(-relative.dot(normal), 0.0);
    let recovery = kn_math::det::clamp(mouth.recovery, 0.0, 1.0);
    let rho = s.density.value();
    let ram = recovery * 0.5 * rho * inflow * inflow;
    let rise = recovery * inflow * inflow / (2.0 * CP_AIR);
    IntakeAir {
        static_pressure: s.pressure,
        pressure: Pascals::new(s.pressure.value() + ram),
        temperature: s.temperature + DeltaKelvin::new(rise),
        density: s.density,
        humidity: s.relative_humidity,
        vapour: s.relative_humidity * saturation_pressure(s.temperature).value() / s.pressure.value().max(1.0),
        inflow,
        water: s.water,
    }
}

#[cfg(test)]
pub(crate) mod tests;
