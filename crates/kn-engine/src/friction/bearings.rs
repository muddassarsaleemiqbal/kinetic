//! The main and rod bearings' temperature, and seizure when the oil fails (`machines-engines.md` §3.3 and §7.1
//! ENG-05: "cutting oil line seizes within 15–45 s under load").
//!
//! A share of the friction power is the bearings'. With the gallery fed, the oil carries it away and the bearings sit
//! near the oil. Starved (gallery under 0.5 bar), the films break down, the bearings run in boundary friction at a
//! multiple of their hydrodynamic loss, and only conduction to the block cools them:
//!
//! ```text
//! C_b dT_b/dt = s_b P_fric · (starved ? k_boundary : 1) − G (T_b − T_oil),   G = G_fed or G_dry
//! ```
//!
//! Above the shells' seizure temperature, `FMEP_seize` rises over 50 K to a value that stops any engine.
//!
//! **All of these numbers are estimates** (no public source in hand): the bearings' share of friction 0.3 (Heywood
//! 2018, Fig. 13.13 puts crankshaft bearings at roughly a quarter to a third of mechanical friction), boundary
//! friction 4× hydrodynamic, a heat capacity of 0.4 kJ/K per litre of displacement, conduction 15 W/K per litre dry,
//! 2 kW/K per litre fed, seizure at 250 °C (tin–aluminium and babbitt overlays soften near 200–230 °C). They put a
//! 4.5 L diesel at rated load to seizure in about half a minute, the middle of the design's range.

/// The gallery pressure below which the bearings are starved, Pa (gauge).
pub const STARVED: f64 = 0.5e5;
/// The bearings' share of friction power.
const SHARE: f64 = 0.3;
/// Boundary friction over hydrodynamic.
const BOUNDARY: f64 = 4.0;
/// Heat capacity per litre of displacement, J/K.
const CAPACITY: f64 = 400.0;
/// Conductance to the oil when fed, W/K per litre.
const FED: f64 = 2000.0;
/// Conductance to the block when dry, W/K per litre.
const DRY: f64 = 15.0;
/// Seizure temperature, K.
const SEIZE: f64 = 523.15;
/// The FMEP of a seized crank, Pa.
const SEIZED_FMEP: f64 = 40e5;

/// The bearings' thermal state.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bearings {
    /// Temperature, K.
    pub temperature: f64,
    /// Energy dissipated while starved, J (the record of damage).
    pub damage: f64,
}

impl Bearings {
    /// Bearings at `t` (K).
    #[must_use]
    pub const fn at(t: f64) -> Self {
        Self { temperature: t, damage: 0.0 }
    }

    /// The extra FMEP of seizure, Pa.
    #[must_use]
    pub fn seize_fmep(&self) -> f64 {
        SEIZED_FMEP * ((self.temperature - SEIZE) / 50.0).clamp(0.0, 1.0)
    }

    /// True once the shells have reached their seizure temperature.
    #[must_use]
    pub fn seized(&self) -> bool {
        self.temperature >= SEIZE
    }

    /// The bearings' friction power multiplier now: boundary friction when starved.
    #[must_use]
    pub fn multiplier(oil_pressure: f64) -> f64 {
        if oil_pressure < STARVED { 1.0 + SHARE * (BOUNDARY - 1.0) } else { 1.0 }
    }

    /// The share of the friction power (the boundary rise already in it) dissipated in the bearings now.
    #[must_use]
    pub fn share(oil_pressure: f64) -> f64 {
        if oil_pressure < STARVED { SHARE * BOUNDARY / (1.0 + SHARE * (BOUNDARY - 1.0)) } else { SHARE }
    }

    /// Steps over `dt` with friction power `p_fric` (W, the boundary rise already in it), the gallery at `oil_pressure`
    /// and the oil at `t_oil`, for an engine of `litres`. Implicit in the conductance; returns the heat given to the oil
    /// or block, W.
    pub fn step(&mut self, dt: f64, p_fric: f64, oil_pressure: f64, t_oil: f64, litres: f64) -> f64 {
        let starved = oil_pressure < STARVED;
        let heat = Self::share(oil_pressure) * p_fric.max(0.0);
        let g = litres * if starved { DRY } else { FED };
        let c = CAPACITY * litres.max(1e-3);
        let t = (c * self.temperature + dt * (heat + g * t_oil)) / (c + dt * g);
        self.temperature = t;
        if starved {
            self.damage += heat * dt;
        }
        g * (t - t_oil)
    }
}
