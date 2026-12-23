//! What drives a statistical vehicle (`lod-systems.md` §3.1), all from its engine's one map: gears to its wheels, a
//! generator to motors on its axles, or a screw in water or air.

mod gears;
mod motors;
mod screw;

use kn_units::{KilogramsPerCubicMeter, Newtons, RadiansPerSecond};

use super::Archetype;
pub use screw::Screw;

/// How a vehicle's engine drives it.
#[derive(Clone, Debug, PartialEq, Default)]
pub enum Drive {
    /// Through its archetype's gears to its wheels.
    #[default]
    Gears,
    /// A generator feeding motors on its axles, a diesel-electric locomotive's: the engine turns at one of its
    /// governor's speeds, whatever the road speed, its driver on the lowest that gives what they need.
    Motors {
        /// Its governor's speeds, lowest first.
        notches: Vec<RadiansPerSecond>,
        /// The most its driven wheels pull before they slip.
        grip: Newtons,
    },
    /// A screw, or several alike, through one ratio; the archetype's efficiency is its shaft line's.
    Screw(Screw),
}

/// What a vehicle's drive is asked for.
#[derive(Clone, Copy, Debug)]
pub(super) struct Need {
    /// Its speed, m/s, and the density it moves through, kg/m³.
    pub(super) v: f64,
    pub(super) density: f64,
    /// The density of the air its engine breathes, kg/m³.
    pub(super) air: f64,
    /// The power its alternator takes off its engine's shaft, W.
    pub(super) alternator: f64,
    /// Whether its engine runs.
    pub(super) running: bool,
    /// The gear it is in, from 0.
    pub(super) gear: u8,
}

impl Need {
    /// The most torque `kind`'s engine has at `w` rad/s in the air it breathes, N·m.
    fn most(&self, kind: &Archetype, w: f64) -> f64 {
        kind.engine.most_in(RadiansPerSecond::new(w), KilogramsPerCubicMeter::new(self.air)).value()
    }
}

/// What a vehicle's engine can give.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Given {
    /// The gear or notch, from 0, and the engine's turns to one of its wheels' or shaft's (0 with motors between).
    pub(super) gear: u8,
    pub(super) ratio: f64,
    /// Its mass with what turns and what water moves with it, kg.
    pub(super) eff: f64,
    /// Its engine's speed, rad/s, and the most push it has there, N.
    pub(super) w: f64,
    pub(super) most: f64,
}

/// What `kind`'s engine can give it, its driver picking the gear, notch or shaft speed for a push of `wanted` with
/// `eff` its `mass` and what moves with it, held under `cap` of the same.
pub(super) fn given(
    kind: &Archetype,
    (need, mass): (Need, f64),
    wanted: impl Fn(f64) -> f64,
    cap: impl Fn(f64) -> f64,
) -> Given {
    let r = kind.radius.value();
    let still = mass + kind.against.carried();
    match &kind.drive {
        Drive::Gears => gears::given(kind, (need, mass), wanted),
        Drive::Motors { notches, grip } => {
            let eff = still + kind.wheels.value() / (r * r);
            motors::given(kind, (notches, grip.value()), (need, eff), wanted(eff).min(cap(eff)))
        }
        Drive::Screw(screw) => screw.given(kind, (need, still), wanted(still).min(cap(still))),
    }
}

/// The torque a push of `force` takes from the crank, N·m; none for a vehicle held back.
pub(super) fn crank(kind: &Archetype, need: Need, given: &Given, force: f64) -> f64 {
    if force <= 0.0 {
        return 0.0;
    }
    match &kind.drive {
        Drive::Gears => force * kind.radius.value() / (given.ratio * kind.efficiency),
        Drive::Motors { .. } => force * need.v / (given.w * kind.efficiency),
        Drive::Screw(screw) => screw.crank(kind, need, force),
    }
}
