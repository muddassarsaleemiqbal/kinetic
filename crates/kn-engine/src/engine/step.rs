//! The engine's state and its step.

use core::f64::consts::PI;

use kn_math::det;

use super::alike::Alike;
use super::cam_drive::CamBelt;
use super::condition::{Condition, closing, grip};
use super::cylinder::{Cylinder, Event};
use super::io::{Books, Inputs, Outputs};
use super::lighting::Lighting;
use super::recirculate::Recirculator;
use super::resting::Resting;
use super::slow::Slowing;
use super::spec::EngineSpec;
use super::turbo::{Shaft, Working};
use crate::air::runners::{Map, Set};
use crate::air::{AirInputs, AirState};
use crate::combustion::{Burn, Surroundings, Table};
use crate::crank::{Balance, ToothSensor};
use crate::exhaust::Emissions;
use crate::exhaust::formation::WHITE;
use crate::friction::{Bearings, STARVED, WARM};
use crate::gas::{CP_EXHAUST, R};
use crate::governor::Governor;
use crate::spec::{SpecError, cylinders};

/// The fuel decision's angle, rad before firing TDC: ahead of every injection and spark.
const DECIDE: f64 = 45.0 * PI / 180.0;
/// The earliest injection the ECU commands, rad before TDC (inside the fuel decision at 45°).
pub(super) const EARLIEST: f64 = 40.0 * PI / 180.0;
/// The friction of pistons fast in their bores, as a mean effective pressure, Pa (as a seized crank's, `friction::bearings`).
const GRIPPED: f64 = 40e5;
/// The share of its charge an engine still gets past the shut flap in its intake (estimate).
const SHUT: f64 = 0.03;
/// How far the hot ports and valves bring a charge from its own temperature to the coolant's: 0.45, which makes a warm
/// engine's power go as the root of its air's temperature about 293 K.
const PORTS: f64 = 0.45;
/// How far over the air its coolant stands before all of that counts, K: a cold engine breathes as its specification says.
const HOT_PORTS: f64 = 50.0;
/// The day an engine's volumetric efficiency is given for, K.
const T_RATED: f64 = 293.15;
/// Below this speed friction is a stiff ramp through zero, rad/s; the hold covers rest.
const STICK: f64 = 2.0;
/// Below this crank speed the bearings count as filmed while the oil is supplied, rad/s (about 500 rpm).
const FILMED: f64 = 50.0;
/// Below this crank speed the cylinders leak down in time, rad/s.
pub(super) const REST: f64 = 5.0;
/// The time constant of a cylinder's leak-down at rest, s (an estimate: a warm engine's compression leaks away over
/// about a second).
const LEAK_DOWN: f64 = 0.5;
/// The oil a cylinder's valve guides pass on a bar of vacuum for each new set's leak past a new set, kg/s (estimate: seals worn to
/// ten times theirs in every cylinder of a four cost it half a litre in an hour on the overrun).
const GUIDES: f64 = 4e-6;
/// The share of its unburnt fuel that is heavy enough to settle beside its soot; the rest is carbon monoxide and light gas (estimate).
const UNBURNT: f64 = 0.1;
/// The time constant the exhaust's mean-value flow and temperature follow the cycles with, s.
const EXHAUST_LAG: f64 = 0.03;

/// A running engine.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Engine {
    /// Its build.
    pub spec: EngineSpec,
    /// Its cycle's angle table.
    pub table: Table,
    /// The air path's state.
    pub air: AirState,
    /// The turbocharger's bearings and seals, if it has one.
    pub shaft: Shaft,
    /// How a tuned intake fills it, and where its cam and flap stand.
    pub(super) fill: Option<Map>,
    /// Where they stand.
    pub set: Set,
    /// The belt that turns its camshaft; none where gears or a chain do.
    #[serde(default)]
    pub cams: Option<CamBelt>,
    /// The brakes on its exhaust and its valves; none unless fitted ([`Engine::fit_brakes`]).
    #[serde(default)]
    pub slowing: Option<Slowing>,
    /// Its coils or magneto and its plugs; without them a petrol engine's every spark jumps ([`Engine::fit_ignition`]).
    #[serde(default)]
    pub lighting: Option<Lighting>,
    /// What rests half its cylinders at a light load; none unless fitted ([`Engine::fit_resting`]).
    #[serde(default)]
    pub resting: Option<Resting>,
    /// The valve that lets exhaust back into its intake; none unless fitted ([`Engine::fit_recirculation`]).
    #[serde(default)]
    pub recirculator: Option<Recirculator>,
    pub(super) cylinders: Vec<Cylinder>,
    /// The cylinder that the others take after, where one is worked out for all ([`Engine::work_alike`]).
    #[serde(default)]
    pub(super) alike: Option<Alike>,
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
    /// The boost controller's integral, actuator opening.
    pub boost_integral: f64,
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
    /// The fuel the last cycle's decision asked for, kg per cylinder.
    pub(super) asked: f64,
    /// The cycles' mean peak pressure, Pa.
    pub p_max: f64,
    /// Mean-value exhaust temperature, K.
    pub t_exhaust: f64,
    pub(super) t_cycle: f64,
    /// What this step's finished cycles made, kg (in `Emissions`' fields).
    pub(super) made: Emissions,
    /// How hard the pistons grip their bores, the mean of the cylinders', 0 to 1.
    pub grip: f64,
    /// The gas this step's finished cycles lost past the rings and through the gasket, kg.
    pub(super) leaked: [f64; 2],
    /// Smoke, smoothed.
    smoke: Emissions,
    /// The soot and the unburnt fuel that its cylinders give, smoothed, kg/s.
    #[serde(default)]
    pub(super) dirt: f64,
    fuel_rate: f64,
    time: f64,
    last_theta: f64,
    decide: usize,
    decide_angle: f64,
}

/// The least viscosity a warm engine's bearings are given, Pa·s, and the share of it their film is gone at: SAE J300's floor for its 40 grades under a
/// bearing's own heat and shear, 2.9 mPa·s at 150 °C, and an estimate.
const FLOOR: (f64, f64) = (2.9e-3, 0.4);
/// The water in the oil that leaves no film, since the drops flash to steam where it is thinnest (estimate).
const MILKY: f64 = 0.15;
/// The share of its fuel that a wholly worn injector, and an unlit petrol cylinder, wash into the sump (estimates).
const DRIBBLES: f64 = 0.03;
const UNLIT: f64 = 0.1;

/// The share of a bearing's film that oil of `viscosity` (Pa·s) carrying `water` still builds.
fn bears(viscosity: f64, water: f64) -> f64 {
    let (least, gone) = FLOOR;
    let thick = (viscosity / least - gone) / (1.0 - gone);
    thick.clamp(0.0, 1.0) * (1.0 - water / MILKY).clamp(0.0, 1.0)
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
        let balance = Balance::new(&layout, spec.reciprocating, [g.crank(), g.rod, g.spacing()], spec.balance_shafts);
        let n = g.count();
        let fill = spec.tuning.map(|t| Map::new(&g, &t, spec.float_speed()));
        let mut engine = Self {
            fill,
            set: Set::default(),
            cams: None,
            slowing: None,
            lighting: None,
            resting: None,
            recirculator: None,
            governor: spec.governor,
            sensor: ToothSensor::new(table.period / n, theta),
            air: AirState::ambient(p, t),
            shaft: Shaft::default(),
            cylinders: Vec::with_capacity(g.cylinders),
            balance,
            rack: 0.0,
            actuator: 1.0,
            boost_integral: 0.0,
            bearings: Bearings::at(t_block),
            books: Books::default(),
            retard: 0.0,
            lambda: 100.0,
            last_fuel: 0.0,
            asked: 0.0,
            p_max: p,
            t_exhaust: t,
            t_cycle: t,
            made: Emissions::default(),
            grip: 0.0,
            leaked: [0.0; 2],
            smoke: Emissions::default(),
            dirt: 0.0,
            fuel_rate: 0.0,
            time: 0.0,
            last_theta: theta,
            alike: None,
            decide,
            decide_angle,
            table,
            spec,
        };
        let env = engine.surroundings(0.0, (t_block, &Condition::default()), p);
        for c in &layout {
            let start = c.fire + engine.table.ivc();
            let shift = ((theta - start) / engine.table.period).floor();
            let mut cyl = Cylinder::new(start + shift * engine.table.period, t_block);
            let mass = p * engine.table.volume.first().copied().unwrap_or(0.0) / (R * t);
            cyl.trap(&engine.table, mass, t, decide, &env, true);
            cyl.fuel(&engine.table, g.cycle, Burn::None, (0.0, 0.0, 0.0), &env, [p, p], false);
            engine.cylinders.push(cyl);
        }
        Ok(engine)
    }

    /// What a cylinder works in at `omega` with its walls at `wall` K and in its `condition`.
    pub(super) fn surroundings(&self, omega: f64, c: (f64, &Condition), p_crankcase: f64) -> Surroundings {
        let g = &self.spec.geometry;
        let (wall, condition) = c;
        Surroundings {
            omega,
            piston_speed: g.stroke * omega.abs() / PI,
            wall,
            crankcase: p_crankcase,
            leak: condition.leak(self.spec.leak * g.bore) + self.stood_open(),
            woschni: 3.26 * det::pow(g.bore, -0.2),
            swept: g.swept(),
            vent: self.vent(),
        }
    }

    /// `k_cyl`, so the cylinders draw `k ω p_m / T_m`, kg·K/(Pa·rad). Its specification's volumetric efficiency is that of a
    /// warm engine at 293 K, its charge heated by the ports on the way in; on a hotter day they heat it less, so an engine
    /// loses about the root of the temperature and not the whole of its air's density (Taylor, *The Internal-Combustion
    /// Engine in Theory and Practice* 1, 2nd ed., ch. 6). Past the speed its valves float at they close late, and what
    /// it draws it gives back.
    fn breathing(&self, i: &Inputs) -> f64 {
        let heated = |air: f64, walls: f64| 1.0 + PORTS * (walls / air.max(1.0) - 1.0);
        let ports = heated(T_RATED, WARM) / heated(i.t_ambient, i.t_coolant);
        let warm = ((i.t_coolant - i.t_ambient) / HOT_PORTS).clamp(0.0, 1.0);
        let filled = self.filled(i.omega) * (1.0 + warm * (ports - 1.0)) * closing(i.omega, self.spec.float_speed());
        filled * self.swells() * self.spec.breathing * self.spec.geometry.swept() * self.spec.geometry.count()
            / (R * self.table.period)
    }

    /// Puts every cylinder's walls where the coolant and the oil, at `t_coolant` and `t_oil` (K), carry off as much as
    /// its share of `heat` (W) gives them: minutes of steady running at once.
    pub fn soak(&mut self, heat: f64, (t_coolant, t_oil): (f64, f64)) {
        let th = self.spec.thermal;
        let litres = 1e3 * self.spec.geometry.swept();
        let (gc, go) = (th.coolant * litres, th.oil * litres);
        let each = heat / self.spec.geometry.count();
        for c in &mut self.cylinders {
            c.wall = (each + gc * t_coolant + go * t_oil) / (gc + go).max(1e-9);
        }
    }

    /// The oil's viscosity over its warm value at `t_oil` (K): what a placed lubrication circuit's bearings leak by.
    #[must_use]
    pub fn viscosity(&self, t_oil: f64) -> f64 {
        self.spec.oil.dynamic(t_oil) / self.spec.oil.dynamic(WARM).max(1e-9)
    }

    /// Steps the engine over `i.dt` from the committed `(i.theta, i.omega)`.
    pub fn step(&mut self, i: &Inputs) -> Outputs {
        let (dt, w, theta) = (i.dt, i.omega, i.theta);
        self.sensor.read(self.last_theta, theta, self.time - dt, dt);
        self.last_theta = theta;
        let command = i.fuel_limit.clamp(0.0, 1.0).min(match self.governor.as_mut() {
            Some(g) => g.update(self.sensor.speed, dt),
            None => i.demand.clamp(0.0, 1.0),
        });
        let lag = if self.spec.fuel.is_diesel() { self.spec.injection.lag } else { 0.0 };
        self.rack += (command - self.rack) * dt / (lag + dt);
        let mu = self.viscosity(i.t_oil) * i.oil_age.max(0.0);
        let oil_pressure = i.oil_pressure.unwrap_or_else(|| self.spec.pump.pressure(w.abs(), mu, i.oil_supply));
        let oil_lost = self.step_shaft(i, oil_pressure);
        let i = &self.turn_cams(Inputs { oil_mist: i.oil_mist + 0.5 * oil_lost, ..*i });
        self.step_cams(w, oil_pressure, dt);
        self.step_resting(i);
        self.step_air(i, mu);
        let ahead = theta + 1.5 * w.max(0.0) * dt + 1e-9;
        self.made = Emissions::default();
        self.leaked = [0.0; 2];
        let knock = self.events(i, ahead);
        // The angle average over the step's predicted span (a small centred span at rest).
        let span = w * dt;
        let (a, b) = if span.abs() > 1e-6 { (theta, theta + span) } else { (theta - 1e-4, theta + 1e-4) };
        let (gas, stale) = self.gas(a, b, i.p_ambient, if w.abs() < REST { dt } else { 0.0 });
        self.books.wall += stale * span.abs();
        let inertia = self.balance.torque(a, b, w);
        // Below a fast idle the shells run on the films the last run left and the cranking squeeze: they are starved
        // only when the oil itself is cut, not because the pump turns too slowly to make its pressure.
        let film = if i.oil_supply > 0.0 && w.abs() < FILMED { oil_pressure.max(STARVED) } else { oil_pressure };
        // A film the oil is too thin or too wet to build stands for a gallery with that much less pressure.
        let film = film * bears(self.spec.oil.dynamic(i.t_oil) * i.oil_age.max(0.0), i.oil_water);
        let fric = |s: &Self, omega: f64| s.friction(omega, mu, film);
        let friction = fric(self, w);
        let damping = ((fric(self, w + 0.1) - fric(self, w - 0.1)) / 0.2).max(0.0);
        let hold = self.friction_magnitude(0.0, mu, film);
        let wet = self.step_water(i);
        self.made.steam += wet.steam;
        let gone = self.leaked.map(|kg| kg / dt.max(1e-9));
        let (q_coolant, q_oil) = self.step_heat(i, friction * w, film);
        self.books.shaft += gas * span;
        self.books.friction += friction * span;
        let blower = self.air.torque_blower;
        self.books.blower += blower * span;
        self.time += dt;
        let ex = 1.0 - det::exp(-dt / EXHAUST_LAG);
        self.t_exhaust += (self.t_cycle - self.t_exhaust) * ex;
        let working = self.spec.geometry.count() * self.working();
        let rate = working * self.last_fuel * w.max(0.0) / self.table.period;
        self.fuel_rate += (rate - self.fuel_rate) * ex;
        self.made.blue += 0.5 * oil_lost * dt + self.guides(i.p_ambient, w) * dt;
        let emissions = self.emissions(dt, ex);
        let out = Outputs {
            torque: gas + inertia - friction - blower + damping * w,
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
            reaction: self.balance.reaction(a, b, w, gas),
            knock,
            gas_to_coolant: gone[1],
            blowby: gone[0],
            fuel_asked: working * self.asked * w.max(0.0) / self.table.period,
            oil_lost,
            coolant: wet.coolant,
            fuel_to_oil: self.washed(w),
            locked: wet.locked.is_some(),
            emissions,
            exhaust_lost: self.air.flow_lost,
        };
        match wet.locked {
            // A piston on water stops the crank within the step, whatever else turns it.
            Some(hold) => Outputs { torque: 0.0, damping: 100.0 * self.spec.inertia / dt.max(1e-9), hold, ..out },
            None => out,
        }
    }

    /// The fuel that does not burn where it should and washes past the rings at `omega`, kg/s: a dribbling injector's off the bore's wall, and a
    /// spark engine's charge that is never lit.
    fn washed(&self, omega: f64) -> f64 {
        let share = |c: &Condition| {
            let unlit = !(c.spark || self.spec.fuel.is_diesel());
            c.injector.max(0.0) * (DRIBBLES * (1.0 - c.spray.clamp(0.0, 1.0)) + if unlit { UNLIT } else { 0.0 })
        };
        let all: f64 = self.cylinders.iter().map(|c| share(&c.condition)).sum();
        all * self.last_fuel * omega.max(0.0) / self.table.period
    }

    /// The oil that worn valve stem seals let down on the manifold's vacuum at `omega`, kg/s.
    fn guides(&self, p_ambient: f64, omega: f64) -> f64 {
        let vacuum = (p_ambient - self.air.p_intake).max(0.0) / 1e5;
        let worn: f64 = self.cylinders.iter().map(|c| (c.condition.seals - 1.0).max(0.0)).sum();
        if omega > REST { GUIDES * worn * det::sqrt(vacuum) } else { 0.0 }
    }

    /// The step's exhaust after the turbine, with the smoke smoothed by `ex`.
    fn emissions(&mut self, dt: f64, ex: f64) -> Emissions {
        let m = self.made;
        let a = &self.air;
        let flow = a.flow_out.max(0.0);
        let drop = if flow > 1e-6 { a.power_turbine / (flow * CP_EXHAUST) } else { 0.0 };
        let rate = |kg: f64| kg / dt.max(1e-9);
        self.smoke.steam += (rate(m.steam) - self.smoke.steam) * ex;
        let hot = (self.t_exhaust - drop).max(200.0);
        let temperature = hot - Self::quenched(self.smoke.steam, (flow, CP_EXHAUST, hot));
        let white = if temperature < WHITE { rate(m.unburnt) } else { 0.0 };
        self.dirt += (rate(m.soot + UNBURNT * m.unburnt) - self.dirt) * ex;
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
            water: self.spec.fuel.water * self.fuel_rate,
            lambda: self.lambda,
            black: self.smoke.black,
            white: self.smoke.white,
            blue: self.smoke.blue,
            steam: self.smoke.steam,
        }
    }

    /// The cylinders' gas torque over `[a, b]`, N·m, and the part of it lost to leak-down at rest. A cycle's table is
    /// integrated at the speed of its events; while the crank stands near rest its charge leaks past the rings and
    /// cools to the walls in time, not in angle, so each cylinder's torque over ambient decays with the time it has
    /// stood (`rest` grows by `still`).
    fn gas(&mut self, a: f64, b: f64, p_ambient: f64, still: f64) -> (f64, f64) {
        let g = self.spec.geometry;
        let ivc = self.table.ivc();
        let (mut total, mut stale) = (0.0, 0.0);
        for c in &mut self.cylinders {
            c.rest += still;
            let fired = (c.traces.work(&self.table, c.start, b) - c.traces.work(&self.table, c.start, a)) / (b - a);
            let tdc = c.start - ivc;
            let ambient = p_ambient * (g.volume(b - tdc) - g.volume(a - tdc)) / (b - a);
            let kept = ambient + (fired - ambient) * det::exp(-c.rest / LEAK_DOWN);
            total += kept;
            stale += fired - kept;
        }
        (total, stale)
    }

    /// Friction torque's magnitude at `omega`, N·m.
    fn friction_magnitude(&self, omega: f64, mu: f64, oil_pressure: f64) -> f64 {
        let g = &self.spec.geometry;
        let sp = g.stroke * omega.abs() / PI;
        let fmep = self.spec.friction.fmep(self.p_max, sp, mu) * Bearings::multiplier(oil_pressure)
            + self.bearings.seize_fmep()
            + GRIPPED * self.grip;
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
                let rim = 0.5 * self.air.omega_tc * t.compressor.diameter;
                let at = (self.air.p_boost, self.air.p_exhaust);
                let open = b.command(&mut self.boost_integral, at, rim, i.dt);
                self.actuator += (open - self.actuator) * i.dt / (b.lag + i.dt);
                if t.turbine.variable { (self.actuator, 0.0) } else { (1.0, self.actuator) }
            }
            _ => (1.0, 0.0),
        };
        let egr = self.recirculates(i);
        let p_after = self.dam(i.p_ambient + i.back_pressure, i.dt);
        let inputs = AirInputs {
            p_ambient: i.p_ambient,
            t_ambient: i.t_ambient,
            omega: i.omega,
            breathing: self.breathing(i) * self.working() * if i.shut { SHUT } else { 1.0 },
            exhaust_flow: self.air.flow_cylinders.max(0.0) + self.fuel_rate,
            t_exhaust: self.t_exhaust,
            p_after,
            throttle: if self.spec.fuel.is_diesel() { 1.0 } else { self.rack },
            leak: i.intake_leak,
            vanes,
            wastegate,
            egr,
            spent: 1.0 / self.lambda.max(1.0),
            gap: i.exhaust_leak,
            erosion: self.shaft.blades,
            t_coolant: i.t_coolant,
            t_sink: i.t_ambient,
            filter: i.filter,
            bearing: det::pow(mu.max(1e-3), 0.3) * self.shaft.drag(),
        };
        path.step(&mut self.air, &inputs, i.dt);
        if !self.shaft.turns() {
            self.air.omega_tc = 0.0;
        }
    }

    /// The turbocharger's shaft over the step, at `oil_pressure` in the gallery: the oil it loses, kg/s.
    fn step_shaft(&mut self, i: &Inputs, oil_pressure: f64) -> f64 {
        let Some(turbo) = self.spec.air.turbo else { return 0.0 };
        let diameter = turbo.compressor.diameter;
        let working = Working {
            wheel: (self.air.omega_tc, diameter),
            oil: (oil_pressure, i.t_oil),
            gas: (self.t_exhaust, i.t_ambient),
            turning: i.omega.abs() > REST,
            surging: self.air.surging,
            dust: i.intake_dust,
        };
        self.shaft.wear(&working, i.dt);
        self.shaft.seeps(oil_pressure, diameter)
    }

    /// Works every cylinder's events due before `ahead`; true if a finished cycle knocked.
    fn events(&mut self, i: &Inputs, ahead: f64) -> bool {
        let mut cylinders = core::mem::take(&mut self.cylinders);
        let mut knock = false;
        let all = cylinders.as_mut_slice();
        for k in 0..all.len() {
            if let Some(c) = all.get_mut(k) {
                c.commit(&self.table, i.theta);
            }
            for _ in 0..4 {
                let Some(c) = all.get_mut(k) else { break };
                match c.due(&self.table, ahead, self.decide_angle) {
                    Some(Event::Trap) => {
                        c.rests = self.goes_to_rest(k);
                        if c.rests {
                            let env = self.surroundings(i.omega, (c.wall, &c.condition), i.p_ambient);
                            let (mass, t) = self.shut_in(c, i.p_ambient);
                            c.trap(&self.table, mass, t, self.decide, &env, false);
                            continue;
                        }
                        let env = self.surroundings(i.omega, (c.wall, &c.condition), i.p_ambient);
                        let mass = self.breathing(i) * self.table.period / self.spec.geometry.count()
                            * self.air.p_intake
                            / self.air.t_intake
                            * if i.shut { SHUT } else { 1.0 };
                        // What its fuel takes out of the charge as it evaporates draws the more of it in.
                        let cools = self.spec.fuel.cools(self.spec.spark.lambda);
                        let mass = mass * self.air.t_intake / (self.air.t_intake - cools);
                        // The charge fills the IVC volume at the manifold's pressure: what η_v takes from the
                        // manifold's density is the residual gas's and the ports' heating, so it sets the temperature.
                        let v = self.table.volume.first().copied().unwrap_or(0.0);
                        let t = (self.air.p_intake * v / (mass.max(1e-12) * R)).max(self.air.t_intake) - cools;
                        if self.alike.as_ref().is_some_and(|a| a.trap((k, all), (mass, t), self.decide, &env)) {
                            continue;
                        }
                        let Some(c) = all.get_mut(k) else { break };
                        c.trap(&self.table, mass, t, self.decide, &env, false);
                        if let Some(a) = &mut self.alike {
                            a.trapped((k, c), (mass, t), env);
                        }
                    }
                    Some(Event::Fuel) => {
                        let f = self.fuel(all, i, k);
                        knock |= f.knock;
                        if let Some(c) = all.get_mut(k) {
                            self.book(&f, c);
                        }
                    }
                    None => break,
                }
            }
        }
        self.cylinders = cylinders;
        knock
    }

    /// Whether one cylinder's cycle is worked out for all of them from now on, as in an engine nobody stands by, or each one's own.
    pub fn work_alike(&mut self, alike: bool) {
        if alike != self.alike.is_some() {
            self.alike = alike.then(Alike::default);
        }
    }

    /// The crank's angle at its last step, rad.
    #[must_use]
    pub const fn angle(&self) -> f64 {
        self.last_theta
    }

    /// The state cylinder `k` is in, by the layout's numbering; `None` past the last.
    #[must_use]
    pub fn condition(&self, k: usize) -> Option<&Condition> {
        self.cylinders.get(k).map(|c| &c.condition)
    }

    /// The same to change: a fault put in, or mended.
    pub fn condition_mut(&mut self, k: usize) -> Option<&mut Condition> {
        self.cylinders.get_mut(k).map(|c| &mut c.condition)
    }

    /// The cylinders' gas-side walls, K.
    pub fn walls(&self) -> impl Iterator<Item = f64> {
        self.cylinders.iter().map(|c| c.wall)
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
        let (limit, mut tight) = (self.spec.hottest_wall(), 0.0);
        for c in &mut self.cylinders {
            let t = (cap * c.wall + i.dt * (gc * i.t_coolant + go * i.t_oil)) / (cap + i.dt * (gc + go));
            c.wall = t;
            tight += grip(t, i.t_coolant);
            c.condition.heated((t, i.t_coolant), limit, i.dt);
            qc += gc * (t - i.t_coolant);
            qo += go * (t - i.t_oil);
        }
        self.grip = tight / self.spec.geometry.count();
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
