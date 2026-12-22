//! One statistical vehicle's step (`lod-systems.md` §3.1): its driver asks for an acceleration, its gear and engine
//! decide the force it gets against the road's grade over the step, rolling resistance and drag,
//!
//! `M_eff dv/dt = τ_e r_g η / r_e − F_brake − M g sin θ − C_rr M g cos θ − ½ ρ C_D A v²`,
//! `M_eff = M + I_w / r_e² + I_e r_g² / r_e²`,
//!
//! and its fuel, charge, heat and wear follow from the same books (issue #150): the alternator's output is shaft
//! power the engine burns fuel for, its regulator gives no more than the load and what the battery takes, the engine's
//! heat comes from its fuel and leaves by its cooling, and the room to the vehicle ahead caps the force before the
//! fuel is counted. The grade is the mean over the stretch the step covers, so a long step gives the climb's work.

use kn_units::{
    Coulombs, Kelvin, Kilograms, Meters, MetersPerSecond, NewtonMeters, Radians, RadiansPerSecond, Seconds, Watts,
};

use super::ring::Ring;
use super::{Archetype, StatAgent, Stranded};

/// Standard gravity, m/s² (ISO 80000-3).
const G: f64 = 9.806_65;

/// What the world around a step is.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Around<'a> {
    pub(crate) ring: &'a Ring,
    /// Air density, kg/m³, and ambient temperature, K.
    pub(crate) air: f64,
    pub(crate) ambient: f64,
}

/// What a vehicle's driver, gears, engine and brakes give it over a step.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Asked {
    gear: u8,
    pub(crate) ratio: f64,
    /// Its mass with what turns in it, kg.
    eff: f64,
    /// What holds it back, N: grade, rolling resistance and drag; and the drag alone.
    resist: f64,
    pub(crate) drag: f64,
    /// Its driven wheels' push (its brakes' pull when negative), N.
    force: f64,
    /// Its engine's speed, rad/s, and the current into its battery, A.
    w: f64,
    into: f64,
    /// The alternator's torque on the engine, N·m.
    pub(crate) shaft: f64,
}

impl Asked {
    /// The torque on its driven wheels, N·m: its engine's push and its brakes' pull, less what turns its engine up.
    pub(crate) fn at_wheels(&self, kind: &Archetype) -> f64 {
        let r = kind.radius.value();
        let rate = (self.force - self.resist) / self.eff;
        self.force * r - kind.flywheel.value() * self.ratio * self.ratio / r * rate
    }

    /// The torque on its engine's crank, N·m: what drives its wheels and its alternator. None while it brakes.
    pub(crate) fn at_crank(&self, kind: &Archetype) -> f64 {
        self.force.max(0.0) * kind.radius.value() / (self.ratio * kind.efficiency) + self.shaft
    }
}

/// What vehicle `a` gives itself over a step of `h` seconds, the vehicle ahead (if any) `gap` metres off at its speed.
pub(crate) fn asks(a: &StatAgent, kind: &Archetype, around: Around<'_>, ahead: Option<(f64, f64)>, h: f64) -> Asked {
    let v = a.speed.value();
    let running = a.fuel.value() > 0.0;
    let wants =
        if running { kind.driver.wants(v, ahead.map(|(gap, u)| (gap, v - u))) } else { -kind.driver.brake.value() };
    let run_guess = (v * h).max(0.1);
    let sin = kn_math::det::clamp(around.ring.climb(a.at.value(), run_guess) / run_guess, -0.999, 0.999);
    let cos = libm::sqrt(1.0 - sin * sin);
    let m = kind.mass.value();
    let drag = 0.5 * around.air * kind.drag_area.value() * v * v.abs();
    let resist = m * G * (sin + kind.rolling * cos) + drag;
    let r = kind.radius.value();
    let mass = |ratio: f64| m + (kind.wheels.value() + kind.flywheel.value() * ratio * ratio) / (r * r);
    let (gear, ratio) = choose(kind, v, running, |ratio| mass(ratio) * wants + resist);
    let eff = mass(ratio);
    let w = engine_speed(kind, v, ratio);
    // The battery and the alternator's shaft torque.
    let (into, shaft) = electrics(a, kind, (running, w), h);
    let most = if running { (kind.engine.most(RadiansPerSecond::new(w)).value() - shaft).max(0.0) } else { 0.0 };
    // Never into the vehicle ahead: the force is held to what ends the step half a metre short of where it will be.
    let room = room(ahead, h);
    let capped = eff * ((2.0 * room / h - v).max(0.0) - v) / h + resist;
    let force =
        kn_math::det::clamp(eff * wants + resist, -m * kind.braking.value(), most * ratio * kind.efficiency / r)
            .min(capped.max(-m * kind.braking.value()));
    // Standing with no wish to go on, its brakes hold it: its engine idles instead of pushing against a rolling
    // resistance that a still wheel does not have.
    let force = if v == 0.0 && wants <= 0.0 { resist.min(0.0) } else { force };
    Asked { gear, ratio, eff, resist, drag, force, w, into, shaft }
}

/// How far a vehicle may go in a step of `h` and still end it half a metre short of the one ahead, m.
fn room(ahead: Option<(f64, f64)>, h: f64) -> f64 {
    ahead.map_or(f64::MAX, |(gap, u)| (gap + u * h - 0.5).max(0.0))
}

/// Vehicle `a`'s books after a step of `h` seconds in which it gave itself `asked`: its fuel, charge, heat, engine
/// hours and gear, where it is and how fast left as they were.
pub(crate) fn booked(a: &StatAgent, kind: &Archetype, ambient: f64, asked: &Asked, h: f64) -> StatAgent {
    let running = a.fuel.value() > 0.0;
    let torque = if running { asked.at_crank(kind) } else { 0.0 };
    let flow =
        if running { kind.engine.fuel(RadiansPerSecond::new(asked.w), NewtonMeters::new(torque)).value() } else { 0.0 };
    let fuel = (a.fuel.value() - flow * h).max(0.0);
    let engine = heat(a.engine.value(), kind, kind.to_coolant * flow * kind.heat_value.value(), (ambient, h));
    StatAgent {
        fuel: Kilograms::new(fuel),
        charge: Coulombs::new(a.charge.value() + asked.into * h),
        engine: Kelvin::new(engine).unwrap_or(a.engine),
        hours: Seconds::new(a.hours.value() + if running { h } else { 0.0 }),
        gear: asked.gear,
        stranded: if fuel <= 0.0 { Stranded::NoFuel } else { a.stranded },
        ..*a
    }
}

/// Vehicle `a` having gone `run` metres on along `ring`, now at speed `v`.
pub(crate) fn moved(a: &StatAgent, ring: &Ring, radius: f64, (run, v): (f64, f64)) -> StatAgent {
    let turn = libm::fmod(a.wheel.value() + run / radius, core::f64::consts::TAU);
    StatAgent {
        at: Meters::new(ring.wrap(a.at.value() + run)),
        speed: MetersPerSecond::new(v),
        odometer: Meters::new(a.odometer.value() + run),
        wheel: Radians::new(turn),
        ..*a
    }
}

/// The agent after a step of `h` seconds, the vehicle ahead (if any) `gap` metres off at its speed.
pub(crate) fn advance(
    a: &StatAgent,
    kind: &Archetype,
    around: Around<'_>,
    ahead: Option<(f64, f64)>,
    h: f64,
) -> StatAgent {
    let v = a.speed.value();
    let asked = asks(a, kind, around, ahead, h);
    let mut v1 = (v + h * (asked.force - asked.resist) / asked.eff).max(0.0);
    let mut run = 0.5 * (v + v1) * h;
    let room = room(ahead, h);
    if run > room {
        // Only when even full braking cannot keep the room: it stops there, its brakes taking the rest.
        run = room;
        v1 = v1.min(run / h);
    }
    moved(&booked(a, kind, around.ambient, &asked, h), around.ring, kind.radius.value(), (run, v1))
}

/// The current into the battery over a step of `h` (negative when it gives) and the alternator's torque on the
/// engine, N·m. Running, the alternator gives the load and what the battery has room for, up to its most; stopped,
/// the battery gives the load until it is flat.
fn electrics(a: &StatAgent, kind: &Archetype, (running, w): (bool, f64), h: f64) -> (f64, f64) {
    let (charge, capacity, load) = (a.charge.value(), kind.capacity.value(), kind.drawn.value());
    let room = (capacity - charge).max(0.0) / h;
    let into = if running { (kind.charging.value() - load).min(room) } else { -load };
    let into = into.max(-charge / h);
    let given = if running { (load + into).max(0.0) } else { 0.0 };
    let power = kind.bus.value() * given / kind.alternator.max(1e-6);
    (into, if running && w > 0.0 { power / w } else { 0.0 })
}

impl Archetype {
    /// Its engine's and coolant's temperature after `h` seconds from `t`, taking `q` from its cylinders in air at
    /// `ambient`, by its cooling: what a near one's own engine warms too.
    #[must_use]
    pub fn warmed(&self, t: Kelvin, q: Watts, ambient: Kelvin, h: Seconds) -> Kelvin {
        Kelvin::new(heat(t.value(), self, q.value(), (ambient.value(), h.value()))).unwrap_or(t)
    }
}

/// The engine's lumped temperature after a step of `h` taking `q` watts from its fuel, in air at `ambient`: below its
/// thermostat it cools through the shut thermostat's conductance; at it, the thermostat opens as far as holds it
/// there, up to the radiator's whole; each stretch is the exact exponential of `C dT/dt = q − UA (T − T_air)`.
fn heat(t: f64, kind: &Archetype, q: f64, (ambient, h): (f64, f64)) -> f64 {
    let (shut, open) = (kind.cooling.0.value().max(1e-9), kind.cooling.1.value().max(1e-9));
    let (c, stat) = (kind.heating.value().max(1e-9), kind.thermostat.value());
    let relax = |t: f64, ua: f64, dt: f64| {
        let settle = ambient + q / ua;
        settle + (t - settle) * libm::exp(-ua * dt / c)
    };
    if t < stat {
        let settle = ambient + q / shut;
        if settle <= stat {
            return relax(t, shut, h);
        }
        // It reaches the thermostat within the step if `(settle − stat)/(settle − t) ≥ e^(−UA h / C)`.
        let reach = -c / shut * libm::log((settle - stat) / (settle - t));
        if reach >= h {
            return relax(t, shut, h);
        }
        return heat(stat, kind, q, (ambient, h - reach));
    }
    let held = q / (stat - ambient).max(1e-9);
    relax(t, kn_math::det::clamp(held, shut, open), h)
}

/// The engine's speed at road speed `v` in a gear of `ratio`: its idle while the clutch slips below it.
fn engine_speed(kind: &Archetype, v: f64, ratio: f64) -> f64 {
    (v * ratio / kind.radius.value()).max(kind.engine.idle().value())
}

/// The gear a driver picks: the highest whose engine speed is above idle (or the lowest) and below the top, that
/// gives the force it needs (`need(ratio)`); failing that, the one that gives most.
fn choose(kind: &Archetype, v: f64, running: bool, need: impl Fn(f64) -> f64) -> (u8, f64) {
    let r = kind.radius.value();
    let (idle, top) = (kind.engine.idle().value(), kind.engine.top().value());
    let force = |ratio: f64| {
        let w = RadiansPerSecond::new(engine_speed(kind, v, ratio));
        if running { kind.engine.most(w).value() * ratio * kind.efficiency / r } else { 0.0 }
    };
    let usable = |k: usize, ratio: f64| {
        let w = v * ratio / r;
        w <= top && (w >= idle || k == 0)
    };
    let gears = kind.gears.iter().copied().enumerate();
    let pick = gears.clone().rev().find(|&(k, ratio)| usable(k, ratio) && force(ratio) >= need(ratio));
    let (k, ratio) = pick.unwrap_or_else(|| {
        gears.filter(|&(_, ratio)| v * ratio / r <= top).fold(
            (0, kind.gears.first().copied().unwrap_or(1.0)),
            |best, g| {
                if force(g.1) > force(best.1) { g } else { best }
            },
        )
    });
    (u8::try_from(k).unwrap_or(u8::MAX), ratio)
}
