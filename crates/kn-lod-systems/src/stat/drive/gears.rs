//! Gears between the engine and the driven wheels, and the driver's pick among them.

use super::{Given, Need};
use crate::stat::Archetype;

/// The share of its engine's top speed that a gear under the one it is in would have to turn it at, or less, for a driver to change down: from any faster they would be at the top again at once, and
/// change back up (an estimate).
const BACKS: f64 = 0.9;

/// What `kind`'s engine can give through the gear its driver picks for a push of `wanted`.
pub(super) fn given(kind: &Archetype, (need, still): (Need, f64), wanted: impl Fn(f64) -> f64) -> Given {
    let r = kind.radius.value();
    let mass = |ratio: f64| still + (kind.wheels.value() + kind.flywheel.value() * ratio * ratio) / (r * r);
    let (gear, ratio) = choose(kind, need, |ratio| wanted(mass(ratio)));
    let w = engine_speed(kind, need.v, ratio);
    let shaft = if w > 0.0 { need.alternator / w } else { 0.0 };
    let most = if need.running { (need.most(kind, w) - shaft).max(0.0) } else { 0.0 };
    Given { gear, ratio, eff: mass(ratio), w, most: most * ratio * kind.efficiency / r }
}

/// The engine's speed at road speed `v` in a gear of `ratio`: its idle while the clutch slips below it.
fn engine_speed(kind: &Archetype, v: f64, ratio: f64) -> f64 {
    (v * ratio / kind.radius.value()).max(kind.engine.idle().value())
}

/// The gear a driver picks: the highest whose engine speed is above idle (or the lowest) and below the top, that
/// gives the force it needs (`need(ratio)`); failing that, the one that gives most. Down from the gear it is in only with speed in hand ([`BACKS`]).
fn choose(kind: &Archetype, asked: Need, need: impl Fn(f64) -> f64) -> (u8, f64) {
    let (r, v) = (kind.radius.value(), asked.v);
    let (idle, top) = (kind.engine.idle().value(), kind.engine.top().value());
    let force = |ratio: f64| {
        if asked.running { asked.most(kind, engine_speed(kind, v, ratio)) * ratio * kind.efficiency / r } else { 0.0 }
    };
    let within = |k: usize, ratio: f64| {
        let most = if k < usize::from(asked.gear) { BACKS * top } else { top };
        v * ratio / r <= most
    };
    let usable = |k: usize, ratio: f64| within(k, ratio) && (v * ratio / r >= idle || k == 0);
    let gears = kind.gears.iter().copied().enumerate();
    let pick = gears.clone().rev().find(|&(k, ratio)| usable(k, ratio) && force(ratio) >= need(ratio));
    let (k, ratio) = pick.unwrap_or_else(|| {
        gears.filter(|&(k, ratio)| within(k, ratio)).fold((0, kind.gears.first().copied().unwrap_or(1.0)), |best, g| {
            if force(g.1) > force(best.1) { g } else { best }
        })
    });
    (u8::try_from(k).unwrap_or(u8::MAX), ratio)
}
