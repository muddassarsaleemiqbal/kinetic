//! Gears between the engine and the driven wheels, and the driver's pick among them.

use kn_units::RadiansPerSecond;

use super::{Given, Need};
use crate::stat::Archetype;

/// What `kind`'s engine can give through the gear its driver picks for a push of `wanted`.
pub(super) fn given(kind: &Archetype, (need, still): (Need, f64), wanted: impl Fn(f64) -> f64) -> Given {
    let r = kind.radius.value();
    let mass = |ratio: f64| still + (kind.wheels.value() + kind.flywheel.value() * ratio * ratio) / (r * r);
    let (gear, ratio) = choose(kind, need.v, need.running, |ratio| wanted(mass(ratio)));
    let w = engine_speed(kind, need.v, ratio);
    let shaft = if w > 0.0 { need.alternator / w } else { 0.0 };
    let most = if need.running { (kind.engine.most(RadiansPerSecond::new(w)).value() - shaft).max(0.0) } else { 0.0 };
    Given { gear, ratio, eff: mass(ratio), w, most: most * ratio * kind.efficiency / r }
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
