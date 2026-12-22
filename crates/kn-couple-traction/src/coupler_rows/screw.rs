//! A screw coupling between twin side buffers (`rail.md` §5.1; EN 15551, EN 15566): the hook pulls only, past its
//! slack, through its drawgear's spring, breaking at 1.25 times its proof load; each buffer pushes only, through its
//! friction spring, and its two heads rub where they slide over one another ([`super::rub`]).

use kn_math::DVec3;
use kn_physics::{ExternalKind, JointError, World};
use kn_rail::coupler::{Draft, Screw};
use kn_units::{Meters, Newtons, NewtonsPerMeter};

use super::gear::{Gear, IDLE, Set, Ways};
use super::link::{Hitch, Link};
use super::rub::Rub;

/// A screw coupling and its two pairs of buffers.
#[derive(Clone, Debug, PartialEq)]
pub struct Buffered {
    hook: Link,
    screw: Screw,
    /// The hook's pull over the last step.
    pull: f64,
    broken: bool,
    buffers: [(Link, Gear); 2],
    /// Each pair of heads' sliding.
    rubs: [Rub; 2],
}

/// The buffers' rows, as the screw's.
pub struct Buffers {
    /// Each pair of facing buffer heads: the first vehicle's, then the second's.
    pub heads: [[Hitch; 2]; 2],
    /// Each buffer's friction spring.
    pub spring: Draft,
    /// The stiffness of each buffer's plunger and casing in series with it.
    pub plunger: NewtonsPerMeter,
    /// The heads' friction on one another: about 0.15 greased and 0.35 dry (`rail.md` §5.1).
    pub friction: f64,
}

impl Buffered {
    /// The hooks of `hooks` joined by `screw`, at rest as they stand (its slack taken up past that), and `buffers`' heads
    /// touching as they stand; the rows are added to `world`.
    ///
    /// # Errors
    ///
    /// The world's refusal of a row, a body that is not in it, a plunger that is not stiff, or two hooks at one point.
    pub fn new(world: &mut World, hooks: [Hitch; 2], screw: Screw, buffers: &Buffers) -> Result<Self, JointError> {
        let k = buffers.plunger.value();
        let rough = buffers.friction;
        let bad = screw.stiffness.value().is_nan() || !rough.is_finite() || rough < 0.0;
        if bad || !k.is_finite() || k <= 0.0 {
            return Err(JointError::BadExternalRow);
        }
        let e = line(world, hooks).ok_or(JointError::BadExternalRow)?;
        let hook = Link::new(world, hooks, e, IDLE)?;
        let gear = Gear::new(buffers.spring, 0.0, k, Ways::Buff);
        let [left, right] = buffers.heads;
        let rub = |world: &mut World, heads| Rub::new(world, heads, e, (k, buffers.friction));
        let rubs = [rub(world, left)?, rub(world, right)?];
        let buffers = [(Link::new(world, left, e, IDLE)?, gear), (Link::new(world, right, e, IDLE)?, gear)];
        Ok(Self { hook, screw, pull: 0.0, broken: false, buffers, rubs })
    }

    /// Sets the rows for the coming step along the hooks' line as it stands. False where a vehicle is gone or the world
    /// refused a row.
    pub fn prepare(&mut self, world: &mut World) -> bool {
        let Some(hooks) = self.hook.points(world) else { return false };
        let Some(e) = line_through(hooks) else { return false };
        let Some(along) = self.hook.along(world, e) else { return false };
        // The drawgear's spring past the slack, drawing the hooks together: `F = −k (x − slack)`, at most nothing.
        let kind = if self.broken {
            IDLE
        } else {
            let kind = ExternalKind::Compliant {
                stiffness: self.screw.stiffness.value(),
                damping: 0.0,
                position: along.x - self.screw.slack.value(),
                least: f64::NEG_INFINITY,
                most: 0.0,
            };
            Set { kind, sprung: true }
        };
        let mut set = self.hook.set(world, &along.sides, kind);
        let h = world.settings().step.value();
        for ((link, gear), rub) in self.buffers.iter_mut().zip(&mut self.rubs) {
            let Some(along) = link.along(world, e) else { return false };
            set &= link.set(world, &along.sides, gear.kind(along.x, along.rate, h));
            set &= rub.prepare(world, link.points(world), e, gear.force());
        }
        set
    }

    /// After the step: the hook's pull, breaking past its ultimate load, and each buffer's closure and branch.
    pub fn finish(&mut self, world: &World) {
        let Some(e) = self.hook.points(world).and_then(line_through) else { return };
        if !self.broken {
            self.pull = -self.hook.force(world);
            self.broken = self.screw.breaks(Newtons::new(self.pull));
        }
        for (link, gear) in &mut self.buffers {
            if let Some(along) = link.along(world, e) {
                gear.read(link.force(world), along.x, along.rate);
            }
        }
        for rub in &mut self.rubs {
            rub.finish(world);
        }
    }

    /// The hook's pull over the last step.
    #[must_use]
    pub fn pull(&self) -> Newtons {
        Newtons::new(if self.broken { 0.0 } else { self.pull })
    }

    /// Each buffer's push over the last step.
    #[must_use]
    pub fn pushes(&self) -> [Newtons; 2] {
        self.buffers.each_ref().map(|(_, gear)| Newtons::new(gear.force()))
    }

    /// Each buffer's closure.
    #[must_use]
    pub fn closures(&self) -> [Meters; 2] {
        self.buffers.each_ref().map(|(_, gear)| Meters::new(gear.closure()))
    }

    /// Whether the hook has broken.
    #[must_use]
    pub const fn broken(&self) -> bool {
        self.broken
    }
}

/// The unit line from the first hook to the second.
fn line(world: &World, [a, b]: [Hitch; 2]) -> Option<DVec3> {
    let pa = world.pose(a.body)?.transform_point(a.point);
    let pb = world.pose(b.body)?.transform_point(b.point);
    line_through([pa, pb])
}

/// The unit line from `a` to `b`.
fn line_through([a, b]: [DVec3; 2]) -> Option<DVec3> {
    (b - a).try_normalize()
}
