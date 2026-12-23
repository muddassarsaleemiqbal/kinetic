//! What the engine reads and gives back each step, and its energy books.

use crate::crank::Wrench;
use crate::exhaust::Emissions;
use crate::friction::WARM;

/// What the engine reads each step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Inputs {
    /// Committed crank angle, rad.
    pub theta: f64,
    /// Committed crank speed, rad/s.
    pub omega: f64,
    /// Step, s.
    pub dt: f64,
    /// Ambient pressure, Pa.
    pub p_ambient: f64,
    /// Ambient temperature, K.
    pub t_ambient: f64,
    /// The share of the ambient pressure that is water vapour's, `[0, 1]`: vapour takes the place of the air that would burn.
    pub vapour: f64,
    /// Coolant at the block, K.
    pub t_coolant: f64,
    /// Oil in the sump, K.
    pub t_oil: f64,
    /// Oil supply to the pump, `[0, 1]` (0 a cut line).
    pub oil_supply: f64,
    /// The gallery's pressure (gauge, Pa) where the lubrication is a placed network (`kn-couple-machines`, `lube`):
    /// it then stands for the internal pump's, whose formula is kept for an engine without one (issue #151).
    pub oil_pressure: Option<f64>,
    /// Rack (diesel) or throttle (spark), `[0, 1]`, when no governor is fitted.
    pub demand: f64,
    /// EGR valve, `[0, 1]`, on an engine whose own controller does not work it (`Engine::fit_recirculation`).
    pub egr: f64,
    /// The most of its rack that its controller allows, `[0, 1]`: one that has run out of DEF is held back.
    pub fuel_limit: f64,
    /// The hole its exhaust leaks by before the turbine or the pipe, m²: a blown manifold gasket, a crack.
    pub exhaust_leak: f64,
    /// The dust that gets past its air filter, kg/s.
    pub intake_dust: f64,
    /// False cuts the fuel (the key off).
    pub fuel_on: bool,
    /// True while the glow plugs are on.
    pub glow: bool,
    /// The air filter's drag over a clean one's.
    pub filter: f64,
    /// The share of the fuel the engine asks for that its fuel system can give, `[0, 1]`.
    pub fuel_supply: f64,
    /// Oil drawn in with the air (a turbocharger's failed seal, an overfull sump), kg/s: a diesel burns it whether it is
    /// asked to or not.
    pub oil_mist: f64,
    /// The oil's viscosity over a new oil's of its grade: soot thickens it, shearing and fuel thin it.
    pub oil_age: f64,
    /// The water churned up in the oil, as a mass fraction.
    pub oil_water: f64,
    /// The hole that lets air in behind the throttle, past what meters it, m².
    pub intake_leak: f64,
    /// True with the flap in the intake shut: what stops a diesel that runs away on its own oil.
    pub shut: bool,
    /// Back pressure of the aftertreatment and silencer over ambient, Pa.
    pub back_pressure: f64,
    /// The coolant's pressure behind the head gasket over the ambient, Pa; none with no coolant there.
    pub water: f64,
}

impl Inputs {
    /// A warm engine at sea level at `(theta, omega)` over `dt`, rack at `demand`.
    #[must_use]
    pub fn warm(theta: f64, omega: f64, dt: f64, demand: f64) -> Self {
        Self {
            theta,
            omega,
            dt,
            p_ambient: 101_325.0,
            t_ambient: 293.15,
            vapour: 0.0,
            t_coolant: WARM,
            t_oil: WARM,
            oil_supply: 1.0,
            oil_pressure: None,
            demand,
            egr: 0.0,
            fuel_limit: 1.0,
            exhaust_leak: 0.0,
            intake_dust: 0.0,
            fuel_on: true,
            glow: false,
            filter: 1.0,
            fuel_supply: 1.0,
            oil_mist: 0.0,
            oil_age: 1.0,
            oil_water: 0.0,
            intake_leak: 0.0,
            shut: false,
            back_pressure: 0.0,
            water: 0.0,
        }
    }
}

/// What the engine gives back each step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Outputs {
    /// The drive's torque `τ₀`, N·m: the shaft feels `τ₀ − c ω` at its new speed.
    pub torque: f64,
    /// The drive's damping `c`, N·m·s/rad (friction's slope; never the governor's).
    pub damping: f64,
    /// The torque the engine holds at rest, N·m (breakaway friction).
    pub hold: f64,
    /// Gas torque over the step, N·m.
    pub gas: f64,
    /// Reciprocating inertia torque over the step, N·m.
    pub inertia: f64,
    /// Friction torque at the committed speed, N·m.
    pub friction: f64,
    /// Heat to the coolant, W.
    pub q_coolant: f64,
    /// Heat to the oil, W.
    pub q_oil: f64,
    /// Heat out of the charge cooler, W.
    pub q_intercooler: f64,
    /// Heat out of the EGR cooler, W.
    pub q_egr: f64,
    /// Oil gallery pressure, Pa gauge.
    pub oil_pressure: f64,
    /// The block's reaction.
    pub reaction: Wrench,
    /// True if a cycle finished this step knocked.
    pub knock: bool,
    /// Gas driven through a failed head gasket into the coolant, kg/s.
    pub gas_to_coolant: f64,
    /// Gas past the rings into the crankcase, kg/s.
    pub blowby: f64,
    /// The fuel the engine asks its fuel system for, kg/s: what it burns is that by `Inputs::fuel_supply`.
    pub fuel_asked: f64,
    /// Oil out of the sump through the turbocharger's seals, kg/s.
    pub oil_lost: f64,
    /// Coolant through a failed head gasket into the cylinders, and out of them past the rings into the sump, kg/s.
    pub coolant: [f64; 2],
    /// Fuel washed down the bores past the rings into the sump, kg/s.
    pub fuel_to_oil: f64,
    /// Whether a piston stands on water, so that the crank cannot turn on.
    pub locked: bool,
    /// The exhaust after the turbine.
    pub emissions: Emissions,
    /// The exhaust that leaks out before it, kg/s, hot, sooty and with its carbon monoxide.
    pub exhaust_lost: f64,
}

/// The engine's energy books since it was built, J (and kg of fuel).
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Books {
    /// Fuel injected, kg.
    pub fuel: f64,
    /// Its heat, `m_f · LHV`.
    pub chemical: f64,
    /// Heat released.
    pub released: f64,
    /// The finished cycles' indicated work.
    pub indicated: f64,
    /// The gas torque's work on the shaft, at the committed speed.
    pub shaft: f64,
    /// Friction's work, at the committed speed.
    pub friction: f64,
    /// The supercharger's drive's work, at the committed speed.
    pub blower: f64,
    /// Wall heat.
    pub wall: f64,
    /// Blow-by enthalpy.
    pub blowby: f64,
    /// Exhaust enthalpy over the charge's.
    pub exhaust: f64,
    /// Cycles finished.
    pub cycles: u64,
    /// Of which knocked.
    pub knocks: u64,
}

impl Books {
    /// The fuel's heat not released (incomplete combustion), J.
    #[must_use]
    pub fn unburnt(&self) -> f64 {
        self.chemical - self.released
    }
}
