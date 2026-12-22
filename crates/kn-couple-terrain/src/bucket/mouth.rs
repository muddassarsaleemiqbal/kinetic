//! What a tilted bucket lets go (`terrain.md` §4.2 A, "Pouring and sticky clay").
//!
//! The soil lies on the floor in a layer `h` deep, pulled by gravity less the bucket's own acceleration: `a_t` along the
//! floor toward the lip, `a_n` into it. It moves out once the pull along the floor passes what holds it: the friction of
//! loose soil on itself, `tan θ` at its angle of repose, and how hard it clings to the steel, `τ`:
//!
//! ```text
//! ρ h a_t > τ + ρ h a_n tan θ
//! ```
//!
//! so a thin layer of sticky clay needs a much steeper tilt than a full bucket's, and dry sand always the same. It goes
//! over the lip at Beverloo's rate through a slot as wide as the lip and as deep as the layer (the constant 1.03 for a slot:
//! Nedderman, *Statics and Kinematics of Granular Materials*, 1992, §10.2), with nothing above it to arch against. A coat stays
//! on the steel, as much as the cling holds up against the whole pull `a`: `τ A / a`. Shaking the bucket raises `a`, and the
//! coat comes off by as much.

use core::f64::consts::FRAC_PI_2;

use kn_math::DVec3;
use kn_physics::World;
use kn_terrain_soil::{Ledger, SoilKind, cling, repose};
use kn_terrain_tool::slot_discharge;
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecondSquared, SquareMeters};

use crate::Load;
use crate::cutter::share;

/// Nedderman's constant for a slot.
const SLOT: f64 = 1.03;
/// The time the soil takes to feel a change of pull, s: a jolt of one step moves none of it.
const FEELS: f64 = 0.02;
/// The layer that no longer flows as one but rolls off, m: a few grains.
const LAST: f64 = 5e-3;

/// An open mouth.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Mouth {
    /// The steel its soil touches, m².
    inside: f64,
    /// The load's velocity after the last step, and the pull it feels, world.
    last: Option<DVec3>,
    pull: DVec3,
}

/// The soil in the bucket as one: its depth, loose density, angle of repose and cling.
struct Layer {
    deep: f64,
    dense: f64,
    repose: f64,
    cling: f64,
}

impl Mouth {
    pub(super) const fn new(inside: SquareMeters) -> Self {
        Self { inside: inside.value(), last: None, pull: DVec3::ZERO }
    }

    /// How many ticks of `load`, `wet` as it is, go over the lip (`across` long, the way `toward` in the body's frame) in
    /// the step just taken.
    pub(super) fn lets_go(&mut self, world: &World, load: &Load, wet: f64, (toward, across): (DVec3, Meters)) -> u64 {
        let step = world.settings().step.value();
        let Some(pull) = self.feels(world, load, step) else { return 0 };
        let mass = load.soil().mass().value();
        if mass <= 0.0 {
            return 0;
        }
        let soil = layer(load, wet, mass);
        let (along, into, whole) = (pull.dot(toward), -pull.y, pull.length());
        let weight = soil.dense * soil.deep;
        let held = soil.cling + weight * into * libm::tan(soil.repose.min(0.99 * FRAC_PI_2));
        if weight * along <= held || whole <= 0.0 {
            return 0;
        }
        let coat = soil.cling * self.inside / whole;
        let free = mass - coat;
        if free <= 0.0 {
            return 0;
        }
        let flow = slot_discharge(
            SLOT,
            KilogramsPerCubicMeter::new(soil.dense),
            MetersPerSecondSquared::new(whole),
            across,
            Meters::new(soil.deep),
            Meters::new(0.0),
        );
        let out = if soil.deep < LAST { free } else { free.min(flow.value() * step) };
        share(load.soil().total(), out / mass)
    }

    /// The pull the load feels, in its body's frame.
    fn feels(&mut self, world: &World, load: &Load, step: f64) -> Option<DVec3> {
        let pose = world.pose(load.body())?;
        let (v, w) = world.velocity(load.body())?;
        let now = v + w.cross(pose.rotation * load.payload().centre);
        let gained = self.last.map_or(DVec3::ZERO, |last| (now - last) / step);
        let felt = world.settings().gravity - gained;
        self.pull = if self.last.is_some() { self.pull + (felt - self.pull) * (step / (FEELS + step)) } else { felt };
        self.last = Some(now);
        Some(pose.rotation.conjugate() * self.pull)
    }
}

/// `load`'s soil, `mass` kg of it, as one layer on its floor: each kind's repose and cling by its share of the mass.
fn layer(load: &Load, wet: f64, mass: f64) -> Layer {
    let part = |kind: SoilKind| {
        let mut one = Ledger::new();
        if one.add(kind, load.soil().ticks(kind)) { one.mass().value() / mass } else { 0.0 }
    };
    let mean = |of: &dyn Fn(SoilKind) -> f64| SoilKind::ALL.iter().map(|&k| part(k) * of(k)).sum::<f64>();
    Layer {
        deep: load.volume() / load.floor_area(),
        dense: mass / load.volume(),
        repose: mean(&|k| repose(k, wet).value()),
        cling: mean(&|k| cling(k, wet).value()),
    }
}
