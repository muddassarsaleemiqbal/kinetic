//! A hopper: soil over a slot with a gate, in a silo's foot, a spreader or a bottom-dumping wagon.
//!
//! - **It runs at Beverloo's rate**, whatever stands over it: an arch that forms and falls all the time over the slot carries what is above, so a full hopper empties no
//!   faster than a nearly empty one, `W = 1.03 ρ √g L (B − k d)^1.5` (Nedderman, *Statics and Kinematics of Granular Materials*, 1992, §10.2).
//! - **Damp or sticky, it hangs up.** Where the soil holds itself across the gate as it stands open ([`kn_terrain_tool::arch`]) nothing comes at all, until the gate is
//!   opened wider or a blow on the wall brings the arch down: that lets go what stands under the next one, as high as the slot is wide.
//! - **Its gate drags** by the friction of what lies on it, which the walls carry most of: `σ = ρ g D (1 − e^(−4 μ K h / D)) / 4 μ K` (Janssen; Nedderman, §5.2).
//!
//! The soil rides on the hopper's body as its payload and leaves as parcels in flight, exact to a tick.

use kn_math::DVec3;
use kn_physics::World;
use kn_terrain::{Commit, Edit};
use kn_terrain_soil::{Ledger, SoilKind, cling, damp_hold, repose};
use kn_terrain_tool::{BEVERLOO_K, arch, slot_discharge};
use kn_units::{
    KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, Newtons, Pascals, Radians, Seconds,
};

use crate::Load;
use crate::cutter::share;

/// Nedderman's constant for a slot.
const SLOT: f64 = 1.03;
/// The friction of soil on steel, and the share of the weight over it that soil presses sideways with (Nedderman, §3.7: 0.4 for most).
const WALL: f64 = 0.4;
const ASIDE: f64 = 0.4;

/// The slot in its foot.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Outlet {
    /// Its middle, in the body's frame, m.
    pub at: DVec3,
    /// Its length.
    pub long: Meters,
    /// Its width with the gate wide open.
    pub wide: Meters,
}

/// A hopper and what is in it.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Hopper {
    id: u32,
    sub: u32,
    load: Load,
    /// The slot.
    pub outlet: Outlet,
    /// How far its gate stands open, 0 to 1.
    pub open: f64,
    /// How wet its soil is, 0 to 1.
    pub wet: f64,
    /// What a blow has loosened and is still to run, kg.
    loosened: f64,
    /// Whether an arch stands over its open gate.
    arched: bool,
}

/// The soil as one: its loose density, friction, hold and grain.
struct Bulk {
    dense: KilogramsPerCubicMeter,
    friction: Radians,
    hold: Pascals,
    grain: f64,
}

impl Hopper {
    /// A shut hopper, `id` in the terrain's commits, whose soil rides as `load`.
    #[must_use]
    pub const fn new(id: u32, load: Load, outlet: Outlet) -> Self {
        Self { id, sub: 0, load, outlet, open: 0.0, wet: 0.0, loosened: 0.0, arched: false }
    }

    /// What is in it.
    #[must_use]
    pub const fn load(&self) -> &Load {
        &self.load
    }

    /// Whether an arch stands over its open gate and nothing runs.
    #[must_use]
    pub const fn arched(&self) -> bool {
        self.arched
    }

    /// Takes in all of `soil`, as wet as `wet`. False, and nothing moved, where its body takes no payload.
    pub fn fill(&mut self, world: &mut World, soil: &mut Ledger, wet: f64) -> bool {
        let filled = self.load.fill(world, soil);
        if filled {
            self.wet = wet;
        }
        filled
    }

    /// The widest gate its soil still hangs up over: by its hold, or by the size of its grains.
    #[must_use]
    pub fn stands_over(&self, gravity: MetersPerSecondSquared) -> Meters {
        self.bulk().map_or(Meters::ZERO, |b| {
            Meters::new(arch(b.hold, b.friction, b.dense, gravity).value().max(BEVERLOO_K * b.grain))
        })
    }

    /// A blow on its wall: an arch over the gate comes down, and what stood under the next one with it.
    pub fn knock(&mut self) {
        if let (true, Some(bulk)) = (self.arched, self.bulk()) {
            let wide = self.outlet.wide.value() * self.open;
            self.loosened = bulk.dense.value() * self.outlet.long.value() * wide * wide;
        }
    }

    /// What it takes to draw the gate from under what lies on it.
    #[must_use]
    pub fn gate_drags(&self, gravity: MetersPerSecondSquared) -> Newtons {
        let Some(bulk) = self.bulk() else { return Newtons::ZERO };
        let (long, wide) = (self.outlet.long.value(), self.outlet.wide.value());
        let across = 4.0 * long * wide / (2.0 * (long + wide));
        let deep = self.load.volume() / self.load.floor_area();
        let walls = 4.0 * WALL * ASIDE / across;
        let presses = bulk.dense.value() * gravity.value() * (1.0 - libm::exp(-walls * deep)) / walls;
        Newtons::new(libm::tan(bulk.friction.value()) * presses * long * wide)
    }

    /// Lets run what does in the step just taken, as parcels in flight. Call it every step.
    pub fn run(&mut self, world: &mut World) -> Vec<Commit> {
        let step = Seconds::new(world.settings().step.value());
        let gravity = MetersPerSecondSquared::new(world.settings().gravity.length());
        let (Some(bulk), Some(pose), Some((v, w))) =
            (self.bulk(), world.pose(self.load.body()), world.velocity(self.load.body()))
        else {
            (self.arched, self.loosened) = (false, 0.0);
            return Vec::new();
        };
        let wide = Meters::new(self.outlet.wide.value() * self.open.clamp(0.0, 1.0));
        let stands = wide.value() > 0.0 && wide.value() <= self.stands_over(gravity).value();
        if !stands {
            // It runs or it is shut: what a blow loosened is part of the rest again.
            self.loosened = 0.0;
        }
        self.arched = stands && self.loosened <= 0.0;
        if self.arched || wide.value() <= 0.0 {
            return Vec::new();
        }
        // Loosened soil runs as though it had no hold.
        let grain = Meters::new(bulk.grain);
        let flow = slot_discharge(SLOT, bulk.dense, gravity, self.outlet.long, wide, grain).value();
        let mass = self.load.soil().mass().value();
        let mut out = (flow * step.value()).min(mass);
        if stands {
            out = out.min(self.loosened);
            self.loosened -= out;
        }
        // The last of it, a layer of a few grains, goes with what went before.
        let ticks = if mass - out < 1e-3 * flow { u64::MAX } else { share(self.load.soil().total(), out / mass) };
        let foot = pose.rotation * self.outlet.at;
        // It falls free from its arch, half the slot's width up.
        let falls = libm::sqrt(gravity.value() * wide.value());
        let speed = v + w.cross(foot) + world.settings().gravity.normalize_or_zero() * falls;
        let gone = self.load.pour(world, ticks);
        let mut commits = Vec::new();
        for kind in SoilKind::ALL {
            let mut left = gone.ticks(kind);
            while left > 0 {
                let ticks = u32::try_from(left).unwrap_or(u32::MAX);
                left -= u64::from(ticks);
                self.sub = self.sub.wrapping_add(1);
                let position = (pose.position + foot).to_array().map(Meters::new);
                let velocity = speed.to_array().map(MetersPerSecond::new);
                commits.push(Commit {
                    body: self.id,
                    sub: self.sub,
                    edit: Edit::Launch { kind, ticks, position, velocity },
                });
            }
        }
        commits
    }

    /// Its soil as one, each kind by its share of the mass; none while it is empty.
    fn bulk(&self) -> Option<Bulk> {
        let mass = self.load.soil().mass().value();
        if mass <= 0.0 {
            return None;
        }
        let mean = |of: &dyn Fn(SoilKind) -> f64| -> f64 {
            let part = |kind: SoilKind| {
                let mut one = Ledger::new();
                if one.add(kind, self.load.soil().ticks(kind)) { one.mass().value() / mass } else { 0.0 }
            };
            SoilKind::ALL.iter().map(|&k| part(k) * of(k)).sum()
        };
        // The grains' own friction: what water adds to a damp heap's angle is counted as the hold it gives them.
        let rubs = |k: SoilKind| repose(k, self.wet).value().min(k.params().repose.value());
        let friction = Radians::new(mean(&rubs));
        let holds = |kind: SoilKind| match kind {
            SoilKind::Sand | SoilKind::Gravel => damp_hold(self.wet, Radians::new(rubs(kind))).value(),
            _ => cling(kind, self.wet).value(),
        };
        Some(Bulk {
            dense: KilogramsPerCubicMeter::new(mass / self.load.volume()),
            friction,
            hold: Pascals::new(mean(&holds)),
            grain: mean(&|k| k.params().grain.value()),
        })
    }
}

#[cfg(test)]
mod tests;
