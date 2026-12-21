//! One statistical vehicle's step (`lod-systems.md` §3.1): its driver asks for an acceleration, its gear and engine
//! decide the force it gets against the road's grade over the step, rolling resistance and drag,
//!
//! `M_eff dv/dt = τ_e r_g η / r_e − F_brake − M g sin θ − C_rr M g cos θ − ½ ρ C_D A v²`,
//! `M_eff = M + I_w / r_e² + I_e r_g² / r_e²`,
//!
//! and its fuel, charge, heat and wear follow. The grade is the mean over the stretch the step covers (the height it
//! climbs over that run), so a long step gives the climb's work exactly.

use kn_units::{
    Coulombs, Kelvin, Kilograms, Meters, MetersPerSecond, NewtonMeters, Radians, RadiansPerSecond, Seconds,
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

/// The agent after a step of `h` seconds, the vehicle ahead (if any) `gap` metres off at its speed.
pub(crate) fn advance(
    a: &StatAgent,
    kind: &Archetype,
    around: Around<'_>,
    ahead: Option<(f64, f64)>,
    h: f64,
) -> StatAgent {
    let v = a.speed.value();
    let running = a.fuel.value() > 0.0;
    let wants =
        if running { kind.driver.wants(v, ahead.map(|(gap, u)| (gap, v - u))) } else { -kind.driver.brake.value() };
    let run_guess = (v * h).max(0.1);
    let sin = kn_math::det::clamp(around.ring.climb(a.at.value(), run_guess) / run_guess, -0.999, 0.999);
    let cos = libm::sqrt(1.0 - sin * sin);
    let m = kind.mass.value();
    let resist = |v: f64| m * G * (sin + kind.rolling * cos) + 0.5 * around.air * kind.drag_area.value() * v * v.abs();
    let r = kind.radius.value();
    let (gear, ratio) = choose(kind, v, running, |ratio| {
        let eff = m + (kind.wheels.value() + kind.flywheel.value() * ratio * ratio) / (r * r);
        eff * wants + resist(v)
    });
    let eff = m + (kind.wheels.value() + kind.flywheel.value() * ratio * ratio) / (r * r);
    let w = engine_speed(kind, v, ratio);
    let most =
        if running { kind.engine.most(RadiansPerSecond::new(w)).value() * ratio * kind.efficiency / r } else { 0.0 };
    let force = kn_math::det::clamp(eff * wants + resist(v), -m * kind.braking.value(), most);
    let mut v1 = (v + h * (force - resist(v)) / eff).max(0.0);
    let mut run = 0.5 * (v + v1) * h;
    // Never into the vehicle ahead: at most to half a metre short of where it will be at its present speed.
    if let Some((gap, u)) = ahead
        && run > (gap + u * h - 0.5).max(0.0)
    {
        run = (gap + u * h - 0.5).max(0.0);
        v1 = v1.min(run / h);
    }
    let torque = force.max(0.0) * r / (ratio * kind.efficiency);
    let burn =
        if running { kind.engine.fuel(RadiansPerSecond::new(w), NewtonMeters::new(torque)).value() * h } else { 0.0 };
    let fuel = (a.fuel.value() - burn).max(0.0);
    let charging = if running { kind.charging.value() } else { 0.0 };
    let charge =
        kn_math::det::clamp(a.charge.value() + (charging - kind.drawn.value()) * h, 0.0, kind.capacity.value());
    let settle = if running { kind.running_at.value() } else { around.ambient };
    let engine = settle + (a.engine.value() - settle) * libm::exp(-h / kind.warming.value().max(1e-9));
    let turn = libm::fmod(a.wheel.value() + run / r, core::f64::consts::TAU);
    StatAgent {
        at: Meters::new(around.ring.wrap(a.at.value() + run)),
        speed: MetersPerSecond::new(v1),
        fuel: Kilograms::new(fuel),
        charge: Coulombs::new(charge),
        engine: Kelvin::new(engine).unwrap_or(a.engine),
        odometer: Meters::new(a.odometer.value() + run),
        hours: Seconds::new(a.hours.value() + if running { h } else { 0.0 }),
        wheel: Radians::new(turn),
        gear,
        stranded: if fuel <= 0.0 { Stranded::NoFuel } else { a.stranded },
        ..*a
    }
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
