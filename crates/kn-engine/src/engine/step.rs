//! The engine's state and its step.

use core::f64::consts::PI;

use kn_math::det;

use super::cylinder::{Cylinder, Event};
use super::spec::EngineSpec;
use crate::air::{AirInputs, AirState};
use crate::combustion::{Burn, Surroundings, Table};
use crate::crank::{Balance, ToothSensor, Wrench};
use crate::exhaust::Emissions;
use crate::exhaust::formation::WHITE;
use crate::friction::{Bearings, WARM};
use crate::gas::{CP_EXHAUST, R};
use crate::governor::Governor;
use crate::spec::{SpecError, cylinders};

/// The fuel decision's angle, rad before firing TDC: ahead of every injection and spark.
const DECIDE: f64 = 45.0 * PI / 180.0;
/// The earliest injection the ECU commands, rad before TDC.
pub(super) const EARLIEST: f64 = 30.0 * PI / 180.0;
/// The charge's rise over the manifold by IVC (residual gas and warm ports), K.
const HEATING: f64 = 15.0;
/// Below this speed friction is a stiff ramp through zero, rad/s; the hold covers rest.
const STICK: f64 = 2.0;
/// The time constant the exhaust's mean-value flow and temperature follow the cycles with, s.
const EXHAUST_LAG: f64 = 0.03;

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
    /// Coolant at the block, K.
    pub t_coolant: f64,
    /// Oil in the sump, K.
    pub t_oil: f64,
    /// Oil supply to the pump, `[0, 1]` (0 a cut line).
    pub oil_supply: f64,
    /// Rack (diesel) or throttle (spark), `[0, 1]`, when no governor is fitted.
    pub demand: f64,
    /// EGR valve, `[0, 1]`.
    pub egr: f64,
    /// False cuts the fuel (the key off).
    pub fuel_on: bool,
    /// True while the glow plugs are on.
    pub glow: bool,
    /// Back pressure of the aftertreatment and silencer over ambient, Pa.
    pub back_pressure: f64,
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
            t_coolant: WARM,
            t_oil: WARM,
            oil_supply: 1.0,
            demand,
            egr: 0.0,
            fuel_on: true,
            glow: false,
            back_pressure: 0.0,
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
    /// The exhaust after the turbine.
    pub emissions: Emissions,
}

/// The engine's energy books since it was built, J (and kg of fuel).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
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

/// A running engine.
#[derive(Clone, Debug, PartialEq)]
pub struct Engine {
    /// Its build.
    pub spec: EngineSpec,
    /// Its cycle's angle table.
    pub table: Table,
    /// The air path's state.
    pub air: AirState,
    cylinders: Vec<Cylinder>,
    /// The pistons' inertia and the block's balance.
    pub balance: Balance,
    /// The governor's speed sensor.
    pub sensor: ToothSensor,
    /// The governor, if fitted.
    pub governor: Option<Governor>,
    /// The rack (or throttle) after its actuator.
    pub rack: f64,
    /// The wastegate's or vanes' opening after its actuator.
    pub actuator: f64,
    /// The bearings.
    pub bearings: Bearings,
    /// The energy books.
    pub books: Books,
    /// The spark ECU's knock retard, rad.
    pub retard: f64,
    /// The last cycle's `λ`.
    pub lambda: f64,
    /// The last cycle's fuel, kg per cylinder.
    pub last_fuel: f64,
    /// The cycles' mean peak pressure, Pa.
    pub p_max: f64,
    /// Mean-value exhaust temperature, K.
    pub t_exhaust: f64,
    pub(super) t_cycle: f64,
    /// What this step's finished cycles made, kg (in `Emissions`' fields).
    pub(super) made: Emissions,
    /// Smoke, smoothed.
    smoke: Emissions,
    fuel_rate: f64,
    time: f64,
    last_theta: f64,
    decide: usize,
    decide_angle: f64,
}

impl Engine {
    /// The engine `spec` at crank angle `theta`, at rest at ambient `(p, t)` with walls and oil at `t_block`.
    ///
    /// # Errors
    /// The layout's, if the cylinders cannot be laid out.
    pub fn new(spec: EngineSpec, theta: f64, p: f64, t: f64, t_block: f64) -> Result<Self, SpecError> {
        let g = spec.geometry;
        let table = Table::new(&g, spec.timing);
        let layout = cylinders(spec.layout, g.cylinders, g.cycle)?;
        let decide = table.theta.partition_point(|&a| a <= -DECIDE).saturating_sub(1).max(1);
        let decide_angle = table.theta.get(decide).copied().unwrap_or(-DECIDE) - table.ivc();
        let balance = Balance::new(&layout, spec.reciprocating, g.crank(), g.rod, spec.balance_shafts);
        let n = g.count();
        let mut engine = Self {
            governor: spec.governor,
            sensor: ToothSensor::new(table.period / n, theta),
            air: AirState::ambient(p, t),
            cylinders: Vec::with_capacity(g.cylinders),
            balance,
            rack: 0.0,
            actuator: 1.0,
            bearings: Bearings::at(t_block),
            books: Books::default(),
            retard: 0.0,
            lambda: 100.0,
            last_fuel: 0.0,
            p_max: p,
            t_exhaust: t,
            t_cycle: t,
            made: Emissions::default(),
            smoke: Emissions::default(),
            fuel_rate: 0.0,
            time: 0.0,
            last_theta: theta,
            decide,
            decide_angle,
            table,
            spec,
        };
        let env = engine.surroundings(0.0, t_block, p);
        for c in &layout {
            let start = c.fire + engine.table.ivc();
            let shift = ((theta - start) / engine.table.period).floor();
            let mut cyl = Cylinder::new(start + shift * engine.table.period, t_block);
            let mass = p * engine.table.volume.first().copied().unwrap_or(0.0) / (R * t);
            cyl.trap(&engine.table, mass, t, decide, &env, true);
            cyl.fuel(&engine.table, g.cycle, Burn::None, (0.0, 0.0, 0.0), &env, p, p);
            engine.cylinders.push(cyl);
        }
        Ok(engine)
    }

    /// What a cylinder works in at `omega` with its walls at `wall`.
    pub(super) fn surroundings(&self, omega: f64, wall: f64, p_crankcase: f64) -> Surroundings {
        let g = &self.spec.geometry;
        Surroundings {
            omega,
            piston_speed: g.stroke * omega.abs() / PI,
            wall,
            crankcase: p_crankcase,
            leak: self.spec.leak * g.bore,
            woschni: 3.26 * det::pow(g.bore, -0.2),
            swept: g.swept(),
        }
    }

    /// `k_cyl`, so the cylinders draw `k ω p_m / T_m`, kg·K/(Pa·rad).
    fn breathing(&self) -> f64 {
        self.spec.breathing * self.spec.geometry.swept() * self.spec.geometry.count() / (R * self.table.period)
    }

    /// The oil's viscosity over its warm value.
    fn viscosity(&self, t_oil: f64) -> f64 {
        self.spec.oil.dynamic(t_oil) / self.spec.oil.dynamic(WARM).max(1e-9)
    }

    /// Steps the engine over `i.dt` from the committed `(i.theta, i.omega)`.
    pub fn step(&mut self, i: &Inputs) -> Outputs {
        let (dt, w, theta) = (i.dt, i.omega, i.theta);
        self.sensor.read(self.last_theta, theta, self.time - dt, dt);
        self.last_theta = theta;
        let command = match self.governor.as_mut() {
            Some(g) => g.update(self.sensor.speed, dt),
            None => i.demand.clamp(0.0, 1.0),
        };
        let lag = if self.spec.fuel.is_diesel() { self.spec.injection.lag } else { 0.0 };
        self.rack += (command - self.rack) * dt / (lag + dt);
        let mu = self.viscosity(i.t_oil);
        self.step_air(i, mu);
        let ahead = theta + 1.5 * w.max(0.0) * dt + 1e-9;
        self.made = Emissions::default();
        let knock = self.events(i, ahead);
        // The angle average over the step's predicted span (a small centred span at rest).
        let span = w * dt;
        let (a, b) = if span.abs() > 1e-6 { (theta, theta + span) } else { (theta - 1e-4, theta + 1e-4) };
        let gas = self.work(b) - self.work(a);
        let gas = gas / (b - a);
        let inertia = self.balance.torque(a, b, w);
        let oil_pressure = self.spec.pump.pressure(w.abs(), mu, i.oil_supply);
        let fric = |s: &Self, omega: f64| s.friction(omega, mu, oil_pressure);
        let friction = fric(self, w);
        let damping = ((fric(self, w + 0.1) - fric(self, w - 0.1)) / 0.2).max(0.0);
        let hold = self.friction_magnitude(0.0, mu, oil_pressure);
        let (q_coolant, q_oil) = self.step_heat(i, friction * w, oil_pressure);
        self.books.shaft += gas * span;
        self.books.friction += friction * span;
        self.time += dt;
        let ex = 1.0 - det::exp(-dt / EXHAUST_LAG);
        self.t_exhaust += (self.t_cycle - self.t_exhaust) * ex;
        let rate = self.spec.geometry.count() * self.last_fuel * w.max(0.0) / self.table.period;
        self.fuel_rate += (rate - self.fuel_rate) * ex;
        let emissions = self.emissions(dt, ex);
        Outputs {
            torque: gas + inertia - friction + damping * w,
            damping,
            hold,
            gas,
            inertia,
            friction,
            q_coolant,
            q_oil,
            q_intercooler: self.air.q_intercooler,
            q_egr: self.air.q_egr,
            oil_pressure,
            reaction: self.balance.reaction(theta, w, gas),
            knock,
            emissions,
        }
    }

    /// The step's exhaust after the turbine, with the smoke smoothed by `ex`.
    fn emissions(&mut self, dt: f64, ex: f64) -> Emissions {
        let m = self.made;
        let a = &self.air;
        let flow = a.flow_out.max(0.0);
        let drop = if flow > 1e-6 { a.power_turbine / (flow * CP_EXHAUST) } else { 0.0 };
        let temperature = (self.t_exhaust - drop).max(200.0);
        let rate = |kg: f64| kg / dt.max(1e-9);
        let white = if temperature < WHITE { rate(m.unburnt) } else { 0.0 };
        self.smoke.black += (rate(m.soot) - self.smoke.black) * ex;
        self.smoke.white += (white - self.smoke.white) * ex;
        self.smoke.blue += (rate(m.blue) - self.smoke.blue) * ex;
        Emissions {
            flow,
            temperature,
            oxygen: (0.232 * (1.0 - 1.0 / self.lambda.max(1.0))).max(0.0),
            soot: rate(m.soot),
            unburnt: rate(m.unburnt),
            nox: rate(m.nox),
            black: self.smoke.black,
            white: self.smoke.white,
            blue: self.smoke.blue,
        }
    }

    /// The cylinders' summed work at absolute angle `theta`, J.
    fn work(&self, theta: f64) -> f64 {
        self.cylinders.iter().map(|c| c.traces.work(&self.table, c.start, theta)).sum()
    }

    /// Friction torque's magnitude at `omega`, N·m.
    fn friction_magnitude(&self, omega: f64, mu: f64, oil_pressure: f64) -> f64 {
        let g = &self.spec.geometry;
        let sp = g.stroke * omega.abs() / PI;
        let fmep = self.spec.friction.fmep(self.p_max, sp, mu) * Bearings::multiplier(oil_pressure)
            + self.bearings.seize_fmep();
        fmep * g.swept() * g.count() / self.table.period
    }

    /// Friction torque at `omega`, signed with it, N·m: a stiff ramp through rest.
    fn friction(&self, omega: f64, mu: f64, oil_pressure: f64) -> f64 {
        self.friction_magnitude(omega, mu, oil_pressure) * omega / omega.abs().max(STICK)
    }

    /// Steps the air path.
    fn step_air(&mut self, i: &Inputs, mu: f64) {
        let path = self.spec.air;
        let (vanes, wastegate) = match (self.spec.boost, path.turbo) {
            (Some(b), Some(t)) => {
                let a = &self.air;
                let over = (a.p_boost - b.limit).max(a.p_exhaust - a.p_boost - b.drive);
                let open = (over / b.band.max(1.0)).clamp(0.0, 1.0);
                self.actuator += (open - self.actuator) * i.dt / (b.lag + i.dt);
                if t.turbine.variable { (self.actuator, 0.0) } else { (1.0, self.actuator) }
            }
            _ => (1.0, 0.0),
        };
        let inputs = AirInputs {
            p_ambient: i.p_ambient,
            t_ambient: i.t_ambient,
            omega: i.omega,
            breathing: self.breathing(),
            exhaust_flow: self.air.flow_cylinders.max(0.0) + self.fuel_rate,
            t_exhaust: self.t_exhaust,
            p_after: i.p_ambient + i.back_pressure,
            throttle: if self.spec.fuel.is_diesel() { 1.0 } else { self.rack },
            vanes,
            wastegate,
            egr: i.egr,
            t_coolant: i.t_coolant,
            t_sink: i.t_ambient,
            bearing: det::pow(mu.max(1e-3), 0.3),
        };
        path.step(&mut self.air, &inputs, i.dt);
    }

    /// Works every cylinder's events due before `ahead`; true if a finished cycle knocked.
    fn events(&mut self, i: &Inputs, ahead: f64) -> bool {
        let mut cylinders = core::mem::take(&mut self.cylinders);
        let mut knock = false;
        for c in &mut cylinders {
            c.commit(&self.table, i.theta);
            for _ in 0..4 {
                match c.due(&self.table, ahead, self.decide_angle) {
                    Some(Event::Trap) => {
                        let env = self.surroundings(i.omega, c.wall, i.p_ambient);
                        let t = self.air.t_intake + HEATING;
                        let mass = self.breathing() * self.table.period / self.spec.geometry.count()
                            * self.air.p_intake
                            / self.air.t_intake;
                        c.trap(&self.table, mass, t, self.decide, &env, false);
                    }
                    Some(Event::Fuel) => {
                        let f = self.fuel(c, i);
                        knock |= f.knock;
                        self.book(&f, c);
                    }
                    None => break,
                }
            }
        }
        self.cylinders = cylinders;
        knock
    }

    /// One cylinder's wall heat capacity, J/K.
    pub(super) fn wall_capacity(&self) -> f64 {
        let g = &self.spec.geometry;
        self.spec.thermal.capacity * 1e3 * g.swept()
    }

    /// The walls, friction and bearings' heat to the coolant and the oil, W.
    fn step_heat(&mut self, i: &Inputs, p_fric: f64, oil_pressure: f64) -> (f64, f64) {
        let th = self.spec.thermal;
        let litres = 1e3 * self.spec.geometry.swept();
        let (gc, go, cap) = (th.coolant * litres, th.oil * litres, self.wall_capacity());
        let (mut qc, mut qo) = (0.0, 0.0);
        for c in &mut self.cylinders {
            let t = (cap * c.wall + i.dt * (gc * i.t_coolant + go * i.t_oil)) / (cap + i.dt * (gc + go));
            c.wall = t;
            qc += gc * (t - i.t_coolant);
            qo += go * (t - i.t_oil);
        }
        let p = p_fric.max(0.0);
        let share = Bearings::share(oil_pressure);
        let litres_engine = litres * self.spec.geometry.count();
        qo += self.bearings.step(i.dt, p, oil_pressure, i.t_oil, litres_engine);
        let rest = (1.0 - share) * p;
        qc += th.friction_to_coolant * rest;
        qo += (1.0 - th.friction_to_coolant) * rest;
        (qc, qo)
    }
}
