//! One statistical vehicle's step (`lod-systems.md` §3.1): its driver asks for an acceleration, its engine and
//! what it drives (gears, motors or a screw) decide the force it gets against the grade over the step and what else
//! holds it back; on a road,
//!
//! `M_eff dv/dt = τ_e r_g η / r_e − F_brake − M g sin θ − C_rr M g cos θ − ½ ρ C_D A v²`,
//! `M_eff = M + I_w / r_e² + I_e r_g² / r_e²`,
//!
//! the drag by the air that meets it in the wind there ([`Blows`]), a ship's and an aircraft's drive and driver by the speed through the water or air that carries it,
//!
//! and its fuel, charge, heat and wear follow from the same books (issue #150): the alternator's output is shaft
//! power the engine burns fuel for, its regulator gives no more than the load and what the battery takes, the engine's
//! heat comes from its fuel and leaves by its cooling, and the room to the vehicle ahead caps the force before the
//! fuel is counted. The grade is the mean over the stretch the step covers, so a long step gives the climb's work.

use kn_units::{
    Coulombs, CubicMeters, Joules, Kelvin, Kilograms, KilogramsPerSecond, Meters, MetersPerSecond, NewtonMeters,
    Radians, RadiansPerSecond, Seconds, Watts,
};

use super::blows::through;
use super::built::laden;
use super::drive::{self, Given, Need};
use super::ring::Ring;
use super::{Against, Archetype, Blows, Gives, Puff, Rubbed, Soft, StatAgent, Stranded};

/// Standard gravity, m/s² (ISO 80000-3).
const G: f64 = 9.806_65;
/// The speed under which a vehicle that cannot push itself on is stuck, m/s.
const CREEPS: f64 = 0.05;

/// What the world around a step is.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Around<'a> {
    pub(crate) ring: &'a Ring,
    /// The density it moves through, kg/m³, and ambient temperature, K.
    pub(crate) air: f64,
    pub(crate) ambient: f64,
    /// The length of its signals' blocks, m, where it has signals.
    pub(crate) block: Option<f64>,
    /// Its stretches of soft ground.
    pub(crate) soft: &'a [Soft],
    /// Its winds and currents.
    pub(crate) blows: &'a [Blows],
}

/// What a vehicle's driver, engine and brakes give it over a step.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Asked {
    given: Given,
    /// What holds it back, N: grade, rolling resistance and drag; and what of it is its shape's and its lift's drag.
    resist: f64,
    pub(crate) drag: f64,
    /// What its tyres' rolling takes of it, N.
    rolls: f64,
    /// Its drive's push (its brakes' pull when negative), N, and the crank torque that takes, N·m.
    pub(crate) force: f64,
    crank: f64,
    /// The current into its battery, A, and the alternator's torque on the engine, N·m.
    into: f64,
    pub(crate) shaft: f64,
    /// Whether the ground holds it back by more than it lets it push with, at a stand.
    stuck: bool,
}

impl Asked {
    /// The torque on its driven wheels, N·m: its engine's push and its brakes' pull, less what turns its engine up.
    pub(crate) fn at_wheels(&self, kind: &Archetype) -> f64 {
        let (r, ratio) = (kind.radius.value(), self.given.ratio);
        let rate = (self.force - self.resist) / self.given.eff;
        self.force * r - kind.flywheel.value() * ratio * ratio / r * rate
    }

    /// The torque on its engine's crank, N·m: what drives it and its alternator. None of the first while it brakes.
    pub(crate) fn at_crank(&self) -> f64 {
        self.crank + self.shaft
    }

    /// The engine's turns to one of its wheels' or shaft's.
    pub(crate) fn ratio(&self) -> f64 {
        self.given.ratio
    }
}

/// What vehicle `a` gives itself over a step of `h` seconds, the vehicle ahead (if any) `gap` metres off at its speed.
pub(crate) fn asks(a: &StatAgent, kind: &Archetype, around: Around<'_>, ahead: Option<(f64, f64)>, h: f64) -> Asked {
    let v = a.speed.value();
    let running = runs(a);
    let past = Blows::at(around.blows, a.at.value());
    let carries = kind.against.carries(past);
    let through = through(v, carries);
    let wants = if running {
        driver(a, kind, around, (through, ahead), h).max(kind.against.least(v, carries, h))
    } else {
        -kind.driver.brake.value()
    };
    let run_guess = (v * h).max(0.1);
    let climb = around.ring.climb(a.at.value(), run_guess, kind.against.along(kind.length));
    let sin = kn_math::det::clamp(climb / run_guess, -0.999, 0.999);
    let cos = libm::sqrt(1.0 - sin * sin);
    let m = kind.weighs(a);
    let q = 0.5 * around.air * through * through.abs();
    let aloft = matches!(kind.against, Against::Air { .. });
    let (met, breathed) = (if aloft { through } else { v }, kind.against.breathes(around.air));
    let drag = kind.built.drag(kind.drag_area, met, kind.against.meets(past), breathed);
    let more = kind.against.more(through, (m * G * cos, laden(m, kind.mass)), q);
    let rolls = m * G * kind.rolling * cos;
    let gives = under(a, kind, around, m * G * cos);
    let resist = m * G * sin + rolls + drag + more + gives.map_or(0.0, |g| g.holds);
    // Never into the vehicle ahead: the force is held to what ends the step half a metre short of where it will be.
    let room = room(ahead, h);
    let capped = |eff: f64| (eff * ((2.0 * room / h - v).max(0.0) - v) / h + resist).max(-m * kind.braking.value());
    let (into, alternator) = electrics(a, kind, running, h);
    let need = Need { v: through, density: around.air, air: breathed, alternator, running, gear: a.gear };
    let given = drive::given(kind, (need, m), |eff| eff * wants + resist, capped);
    let force =
        kn_math::det::clamp(given.eff * wants + resist, -m * kind.braking.value(), given.most).min(capped(given.eff));
    // Standing with no wish to go on, its brakes hold it: its engine idles instead of pushing against a rolling
    // resistance that a still wheel does not have.
    let force = if v == 0.0 && wants <= 0.0 { resist.min(0.0) } else { force };
    let force = gives.map_or(force, |g| force.min(g.pushes));
    let stuck = v < CREEPS && wants > 0.0 && gives.is_some_and(|g| g.pushes < resist);
    let shaft = if running && given.w > 0.0 { alternator / given.w } else { 0.0 };
    Asked {
        given,
        resist,
        drag: drag + more,
        rolls,
        force,
        crank: drive::crank(kind, need, &given, force),
        into,
        shaft,
        stuck,
    }
}

/// What the ground vehicle `a` is on does to it, `weight` N on its wheels, where that is soft.
fn under(a: &StatAgent, kind: &Archetype, around: Around<'_>, weight: f64) -> Option<Gives> {
    let ground = around.soft.iter().find(|s| s.along.contains(&a.at.value()))?;
    Some(ground.under(&kind.treads?, weight))
}

/// Whether vehicle `a`'s engine runs: fuelled, and not stopped for good.
fn runs(a: &StatAgent) -> bool {
    a.fuel.value() > 0.0 && a.stranded == Stranded::No
}

/// The acceleration a vehicle's driver asks for, m/s², one that is carried by its speed `through` what carries it: by the vehicle ahead, or on a signalled way by its signals.
fn driver(
    a: &StatAgent,
    kind: &Archetype,
    around: Around<'_>,
    (through, ahead): (f64, Option<(f64, f64)>),
    h: f64,
) -> f64 {
    let v = a.speed.value();
    let Some(block) = around.block else {
        return kind.driver.carried((through, v), ahead.map(|(gap, u)| (gap, v - u)));
    };
    let clear = ahead.map(|(gap, _)| {
        // The signal at the start of the block its leader's tail stands in stops it.
        let tail = around.ring.wrap(a.at.value() + gap);
        gap - (tail - block * libm::floor(tail / block))
    });
    kind.driver.signalled(v, clear, h)
}

/// How far a vehicle may go in a step of `h` and still end it half a metre short of the one ahead, m.
fn room(ahead: Option<(f64, f64)>, h: f64) -> f64 {
    ahead.map_or(f64::MAX, |(gap, u)| (gap + u * h - 0.5).max(0.0))
}

/// Vehicle `a`'s books after a step of `h` seconds in which it gave itself `asked`: its fuel, charge, heat, engine
/// hours and gear, where it is and how fast left as they were.
pub(crate) fn booked(a: &StatAgent, kind: &Archetype, around: Around<'_>, asked: &Asked, h: f64) -> StatAgent {
    let running = runs(a);
    let torque = if running { asked.at_crank() } else { 0.0 };
    let flow = if running {
        kind.engine.fuel(RadiansPerSecond::new(asked.given.w), NewtonMeters::new(torque)).value()
    } else {
        0.0
    };
    let fuel = (a.fuel.value() - flow * h).max(0.0);
    let at = (RadiansPerSecond::new(asked.given.w), NewtonMeters::new(torque));
    let puff = kind.smoke.as_ref().filter(|_| running).map_or(Puff::default(), |s| {
        a.puff.after(s, &kind.engine, at, (KilogramsPerSecond::new(flow), Seconds::new(h)))
    });
    let engine = heat(a.engine.value(), kind, kind.to_coolant * flow * kind.heat_value.value(), (around.ambient, h));
    let charge = a.charge.value() + asked.into * h;
    let pumped = if running { kind.limits.pumps.value() } else { 0.0 };
    let flooded = (a.flooded.value() + (a.breach.floods().value() - pumped) * h).max(0.0);
    let under = flooded > 0.0 && kind.built.founders(kind.weighs(a), around.air);
    let why = if under || flooded > kind.limits.reserve.value() {
        Some(Stranded::Foundered)
    } else if !running {
        None
    } else if fuel <= 0.0 {
        Some(Stranded::NoFuel)
    } else if charge <= 0.0 && kind.limits.electric && kind.charging.value() < kind.drawn.value() {
        Some(Stranded::NoCharge)
    } else if engine >= kind.limits.boils.value() {
        Some(Stranded::Overheated)
    } else if asked.stuck {
        Some(Stranded::Bogged)
    } else {
        None
    };
    StatAgent {
        fuel: Kilograms::new(fuel),
        charge: Coulombs::new(charge),
        flooded: CubicMeters::new(flooded),
        engine: Kelvin::new(engine).unwrap_or(a.engine),
        hours: Seconds::new(a.hours.value() + if running { h } else { 0.0 }),
        gear: asked.given.gear,
        puff,
        stranded: why.map_or(a.stranded, |why| kind.against.stopped(why)),
        ..*a
    }
}

/// Vehicle `a` having gone `run` metres on along `ring`, now at speed `v`.
pub(crate) fn moved(a: &StatAgent, ring: &Ring, radius: f64, (run, v): (f64, f64)) -> StatAgent {
    let turn = libm::fmod(a.wheel.value() + run / radius, core::f64::consts::TAU);
    // A near one's body may have rolled back.
    let turn = if turn < 0.0 { turn + core::f64::consts::TAU } else { turn };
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
    if a.stranded.gone() {
        return StatAgent {
            speed: if a.stranded == Stranded::Aloft { a.speed } else { MetersPerSecond::new(0.0) },
            ..*a
        };
    }
    let v = a.speed.value();
    let asked = asks(a, kind, around, ahead, h);
    let mut v1 = (v + h * (asked.force - asked.resist) / asked.given.eff).max(0.0);
    let mut run = 0.5 * (v + v1) * h;
    let room = room(ahead, h);
    if run > room {
        // Only when even full braking cannot keep the room: it stops there, its brakes taking the rest.
        run = room;
        v1 = v1.min(run / h);
    }
    let b = StatAgent { rubbed: rubs(a, kind, &asked, run), ..booked(a, kind, around, &asked, h) };
    moved(&b, around.ring, kind.radius.value(), (run, v1))
}

/// What `a` has rubbed away once it has gone `run` metres more as it `asked`: a tread under a pull `F` slips by `F / C` of its
/// way (`tyres.md` §3), so slides through `F² / C` of work a metre, `F` its wheels' push less what turning them takes, and
/// its brakes take what holds it back. Its engine's own drag, which its map does not have, is its brakes' here.
fn rubs(a: &StatAgent, kind: &Archetype, asked: &Asked, run: f64) -> Rubbed {
    let pull = asked.force - asked.rolls;
    let slid = kind.slip.map_or(0.0, |[driven, all]| {
        let c = if asked.force > 0.0 { driven } else { all };
        pull * pull / c.value().max(1.0) * run
    });
    let braked = (-asked.force).max(0.0) * run;
    Rubbed { treads: a.rubbed.treads + Joules::new(slid), brakes: a.rubbed.brakes + Joules::new(braked) }
}

/// The current into the battery over a step of `h` (negative when it gives) and the power the alternator takes off the
/// engine, W. Running, the alternator gives the load and what the battery has room for, up to its most; stopped, the
/// battery gives the load until it is flat.
fn electrics(a: &StatAgent, kind: &Archetype, running: bool, h: f64) -> (f64, f64) {
    let (charge, capacity, load) = (a.charge.value(), kind.capacity.value(), kind.drawn.value());
    let room = (capacity - charge).max(0.0) / h;
    let into = if running { (kind.charging.value() - load).min(room) } else { -load };
    let into = into.max(-charge / h);
    let given = if running { (load + into).max(0.0) } else { 0.0 };
    (into, kind.bus.value() * given / kind.alternator.max(1e-6))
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
