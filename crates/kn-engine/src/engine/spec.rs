//! What an engine is built from: its geometry and layout, fuel, valve timing, air path, friction and oil, fuel
//! system, ignition, thermal masses and governor.
//!
//! The defaults below that carry no citation are estimates, listed as such in `docs/decisions.md` §219.

use core::f64::consts::PI;

use super::boost::Boost;
use crate::air::AirPath;
use crate::air::runners::Tuning;
use crate::combustion::Timing;
use crate::friction::{ChenFlynn, OilGrade, OilPump};
use crate::governor::Governor;
use crate::spec::{Fuel, Geometry, Layout};

/// The diesel fuel system.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Injection {
    /// Fuel per cylinder per cycle at full rack, kg.
    pub full: f64,
    /// The start of combustion the ECU aims for, rad from firing TDC (negative before): it injects earlier by the
    /// ignition delay it estimates at the motored TDC state, at most 40° before TDC.
    pub soc: f64,
    /// The smoke limiter's least air–fuel equivalence `λ`.
    pub smoke_lambda: f64,
    /// The rack actuator's first-order time constant, s.
    pub lag: f64,
    /// A glow plug's lift of the charge it ignites in, K, while on.
    pub glow: f64,
}

impl Injection {
    /// A common-rail system: combustion aimed at TDC, a 1.4 smoke limit, a 20 ms actuator, 150 K of glow-plug assist.
    #[must_use]
    pub fn common_rail(full: f64) -> Self {
        Self { full, soc: 0.0, smoke_lambda: 1.4, lag: 0.02, glow: 150.0 }
    }
}

/// The spark engine's ignition and its ECU.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Spark {
    /// Base spark advance, rad before TDC (positive).
    pub advance: f64,
    /// Burn duration (0–100 %), rad.
    pub duration: f64,
    /// Target `λ`.
    pub lambda: f64,
    /// The ECU's retard on a knocking cycle, rad.
    pub retard_step: f64,
    /// Its recovery per cycle without knock, rad.
    pub recover_step: f64,
    /// True when the ECU's knock control is fitted.
    pub knock_control: bool,
}

impl Spark {
    /// A port-injected petrol engine's: 25° advance, a 55° burn, `λ` 1, retard 1.5° a knock, recover 0.1° a cycle.
    #[must_use]
    pub fn typical(advance_deg: f64) -> Self {
        Self {
            advance: advance_deg * PI / 180.0,
            duration: 55.0 * PI / 180.0,
            lambda: 1.0,
            retard_step: 1.5 * PI / 180.0,
            recover_step: 0.1 * PI / 180.0,
            knock_control: true,
        }
    }
}

/// The walls' thermal masses and their paths to the coolant and the oil.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Thermal {
    /// Wall heat capacity per litre of displacement, J/K.
    pub capacity: f64,
    /// Wall-to-coolant conductance per litre, W/K.
    pub coolant: f64,
    /// Wall-to-oil (piston cooling) conductance per litre, W/K.
    pub oil: f64,
    /// The share of ring and valve-train friction (all but the bearings') that heats the coolant; the rest the oil.
    pub friction_to_coolant: f64,
}

impl Default for Thermal {
    fn default() -> Self {
        Self { capacity: 1500.0, coolant: 85.0, oil: 28.0, friction_to_coolant: 0.5 }
    }
}

/// An engine's whole build.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct EngineSpec {
    /// The cylinders' geometry.
    pub geometry: Geometry,
    /// Their layout.
    pub layout: Layout,
    /// The fuel.
    pub fuel: Fuel,
    /// Valve or port timing.
    pub timing: Timing,
    /// The air path.
    pub air: AirPath,
    /// The volumetric efficiency the breathing is scaled by: all of it, or with `tuning` what the ports' heat takes of it.
    pub breathing: f64,
    /// Its intake's runners, valves and cams, where they are built: without them it breathes alike at every speed.
    pub tuning: Option<Tuning>,
    /// Chen–Flynn's coefficients.
    pub friction: ChenFlynn,
    /// The oil.
    pub oil: OilGrade,
    /// The internal oil pump.
    pub pump: OilPump,
    /// Reciprocating mass per cylinder (piston, pin, rings and a third of the rod), kg.
    pub reciprocating: f64,
    /// True when Lanchester balance shafts cancel the second order.
    pub balance_shafts: bool,
    /// Rotating inertia (crank, flywheel, the rods' rotating share), kg·m².
    pub inertia: f64,
    /// Effective blow-by area per metre of bore, m (the rings' gap).
    pub leak: f64,
    /// The diesel fuel system (ignored by a spark engine).
    pub injection: Injection,
    /// The spark engine's ignition (ignored by a diesel).
    pub spark: Spark,
    /// The boost controller, if the turbo has one.
    pub boost: Option<Boost>,
    /// The walls' thermal paths.
    pub thermal: Thermal,
    /// The governor, if fitted (it then sets the rack and `demand` is ignored).
    pub governor: Option<Governor>,
}
