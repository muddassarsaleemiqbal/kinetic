//! A boat's engine and screw (`air-water-hydro.md` §5.1): a governed marine diesel of `kn-engine`, its reduction gear, and a screw on
//! the shaft, whose torque the engine has to find. A screw that loads up as the boat slows pulls the engine down off its governor; one
//! that comes out of a wave lets it race until the governor catches it.

use kn_engine::engine::{Engine, EngineSpec, Inputs};
use kn_hydro::{Immersion, Loads, Screw};
use kn_math::det;
use kn_units::{KilogramsPerCubicMeter, MetersPerSecond, RadiansPerSecond};

use super::boat::SEA;

/// An engine turning a screw through a gear.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Drive {
    engine: Engine,
    screw: Screw,
    /// Engine turns a turn of the screw.
    gear: f64,
    /// The engine's, the gear's and the screw's inertia at the crank, kg·m².
    inertia: f64,
    theta: f64,
    omega: f64,
    /// The water round its cylinders, K, warm unless its cooling is run, and the heat it gives it, W.
    pub coolant: f64,
    /// See `coolant`.
    pub heat: f64,
    /// The heat its oil's cooler gives it, W.
    pub oil: f64,
}

impl Drive {
    /// The engine of `spec` on its governor's speed, turning `screw` through `gear`; the turning parts' `inertia` at the crank, kg·m². `None`
    /// for an engine with no governor or one that cannot be built.
    #[must_use]
    pub fn new(spec: EngineSpec, screw: Screw, gear: f64, inertia: f64) -> Option<Self> {
        let omega = spec.governor?.setpoint;
        let engine = Engine::new(spec, 0.0, 101_325.0, 288.15, 363.15).ok()?;
        Some(Self { engine, screw, gear, inertia, theta: 0.0, omega, coolant: 363.15, heat: 0.0, oil: 0.0 })
    }

    /// Its crank's speed, rad/s.
    #[must_use]
    pub const fn speed(&self) -> f64 {
        self.omega
    }

    /// The screw's angle, rad, and speed, rad/s.
    #[must_use]
    pub const fn turning(&self) -> (f64, f64) {
        (self.theta / self.gear, self.omega / self.gear)
    }

    /// Its screw.
    #[must_use]
    pub const fn screw(&self) -> Screw {
        self.screw
    }

    /// Runs it for `dt` seconds with the screw in water coming in at `inflow`, as `immersion` has it, or out of the water with none; what
    /// the screw does.
    pub fn run(&mut self, inflow: MetersPerSecond, immersion: Option<&Immersion>, dt: f64) -> Option<Loads> {
        let screw = self.screw;
        let loads = |crank: f64| {
            let shaft = RadiansPerSecond::new(crank / self.gear);
            immersion.map(|i| screw.loads(KilogramsPerCubicMeter::new(SEA), shaft, inflow, i))
        };
        let at_crank = |crank: f64| loads(crank).map_or(0.0, |l| l.torque.value() / self.gear);
        let now = loads(self.omega);
        let resists = now.map_or(0.0, |l| l.torque.value() / self.gear);
        let nudge = det::max(1e-3 * self.omega, 1e-3);
        let slope = det::max((at_crank(self.omega + nudge) - resists) / nudge, 0.0);
        let inputs = Inputs { t_coolant: self.coolant, ..Inputs::warm(self.theta, self.omega, dt, 0.0) };
        let out = self.engine.step(&inputs);
        (self.heat, self.oil) = (out.q_coolant, out.q_oil);
        let turned = (self.inertia * self.omega + dt * (out.torque - resists + slope * self.omega))
            / (self.inertia + dt * (out.damping + slope));
        self.omega = if turned.is_finite() { det::max(turned, 0.0) } else { 0.0 };
        self.theta += self.omega * dt;
        now
    }
}
