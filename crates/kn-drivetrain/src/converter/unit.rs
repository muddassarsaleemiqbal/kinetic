//! A torque converter between a pump (impeller) shaft and a turbine shaft (`machines-drivetrain.md` §3.1).
//!
//! Its torques' slopes are large at speed against a light turbine, so they are solved implicitly; and they cannot all
//! be a drive's damping, which is diagonal: with the cross terms explicit, near the coupling point the torques failed
//! to balance by 22 N·m at 240 Hz (pre-validation 2026-12-12, §3.4). So the damping matrix `C = −∂τ/∂ω` is split:
//! - a **symmetric damper row** `c (ω_p − ω_t)` between the two shafts, `c = max(0, −(C_pt + C_tp) / 2)`, the cross
//!   terms' symmetric part;
//! - **diagonal drive damping** for the rest of each diagonal, `C_pp − c` and `C_tt − c` (none where negative);
//! - and the rest, the cross terms' skew part and any negative diagonal, **explicit** at the step's start: each
//!   drive's effort is set so the three together give the law's torques exactly there.
//!
//! The torques it reports are what the solver applied: each drive's line at the end rates plus the row's force. The
//! stator's reaction is minus their sum, so `τ_p + τ_t + τ_st = 0` exactly (DT-09), and the heat is the power the pump
//! took less the power the turbine gave, `P_heat = −(τ_p ω_p + τ_t ω_t)`, at the end rates.

use kn_units::{Joules, NewtonMeters, Watts};

use super::law::ConverterLaw;
use crate::line::{Driveline, Motion, Part, Plan, RowId, RowKind, Shaft, Solved};

/// A torque converter.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Converter {
    law: ConverterLaw,
    pump: Shaft,
    turbine: Shaft,
    row: RowId,
    lines: [(f64, f64); 2],
    torques: [f64; 3],
    power: f64,
    heat: f64,
}

impl Converter {
    /// A converter of `law` from `pump` to `turbine`.
    pub fn new(line: &mut Driveline, pump: Shaft, turbine: Shaft, law: ConverterLaw) -> Self {
        let row = line.row((pump, 1.0), Some((turbine, -1.0)), RowKind::OPEN);
        Self { law, pump, turbine, row, lines: [(0.0, 0.0); 2], torques: [0.0; 3], power: 0.0, heat: 0.0 }
    }

    /// Its law.
    #[must_use]
    pub const fn law(&self) -> &ConverterLaw {
        &self.law
    }

    /// The torque on the pump over the last step (negative: it loads the engine).
    #[must_use]
    pub const fn pump_torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torques[0])
    }

    /// The torque on the turbine over the last step.
    #[must_use]
    pub const fn turbine_torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torques[1])
    }

    /// The stator's reaction on the housing over the last step, `−(τ_p + τ_t)`.
    #[must_use]
    pub const fn stator_torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torques[2])
    }

    /// The heat put into the oil over the last step, `−(τ_p ω_p + τ_t ω_t)`.
    #[must_use]
    pub const fn heat_rate(&self) -> Watts {
        Watts::new(self.power)
    }

    /// The heat put into the oil since it was built.
    #[must_use]
    pub const fn heat_made(&self) -> Joules {
        Joules::new(self.heat)
    }
}

impl Part for Converter {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        let (p, t) = (motion.rate(self.pump), motion.rate(self.turbine));
        let (tau_p, tau_t) = self.law.torques(p, t);
        let [[dpp, dpt], [dtp, dtt]] = self.law.slopes(p, t);
        let c = (0.5 * (dpt + dtp)).max(0.0);
        let (dp, dt) = ((-dpp - c).max(0.0), (-dtt - c).max(0.0));
        plan.set(self.row, if c > 0.0 { RowKind::damper(c) } else { RowKind::OPEN });
        // At the start rates the row puts `−c (p − t)` on the pump and `+c (p − t)` on the turbine.
        let ep = tau_p + dp * p + c * (p - t);
        let et = tau_t + dt * t - c * (p - t);
        self.lines = [(ep, dp), (et, dt)];
        plan.drive(self.pump, ep, dp);
        plan.drive(self.turbine, et, dt);
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        let (p, t) = (motion.rate(self.pump), motion.rate(self.turbine));
        let row = solved.force(self.row);
        let [(ep, dp), (et, dt)] = self.lines;
        let tau_p = ep - dp * p + row;
        let tau_t = et - dt * t - row;
        self.torques = [tau_p, tau_t, -(tau_p + tau_t)];
        self.power = -(tau_p * p + tau_t * t);
        self.heat += self.power * motion.step();
    }

    fn heat(&self) -> f64 {
        self.heat
    }
}
