//! Motors on the axles fed by an engine's generator (a diesel-electric locomotive): the engine's speed is its
//! governor's, not the road's, so the pull is the power over the speed, up to the wheels' grip (Iwnicki (ed.),
//! *Handbook of Railway Vehicle Dynamics*, 2006, ch. 9).

use kn_units::RadiansPerSecond;

use super::{Given, Need};
use crate::stat::Archetype;

/// What `kind`'s engine can give at the lowest of its `notches` that gives a push of `wanted`, up to `grip`, N.
pub(super) fn given(
    kind: &Archetype,
    (notches, grip): (&[RadiansPerSecond], f64),
    (need, eff): (Need, f64),
    wanted: f64,
) -> Given {
    let pull = |w: f64| {
        let engine = (kind.engine.most(RadiansPerSecond::new(w)).value() * w - need.alternator).max(0.0);
        (engine * kind.efficiency / need.v.abs().max(1e-3)).min(grip)
    };
    let at = |(k, w): (usize, f64)| {
        let most = if need.running { pull(w) } else { 0.0 };
        Given { gear: u8::try_from(k).unwrap_or(u8::MAX), ratio: 0.0, eff, w, most }
    };
    let idle = at((0, kind.engine.idle().value()));
    let notches = notches.iter().map(|w| w.value()).enumerate();
    notches
        .map(at)
        .fold(None, |best: Option<Given>, g| match best {
            // The lowest that gives enough; failing that, the lowest of those that give the most.
            Some(b) if b.most >= wanted.min(grip) || b.most >= g.most => Some(b),
            _ => Some(g),
        })
        .unwrap_or(idle)
}
