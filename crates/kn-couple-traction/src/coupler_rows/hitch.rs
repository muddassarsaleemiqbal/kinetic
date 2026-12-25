//! A coupled pair of knuckles: its draft gear behind its slack, in series with its shank, and the knuckle's shear.

use kn_physics::{JointError, World};
use kn_rail::coupler::Knuckle;
use kn_units::{Meters, Newtons, NewtonsPerMeter};

use super::gear::{Gear, IDLE, Ways};
use super::link::{Hitch, Link};

/// Two vehicles' knuckles coupled.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Coupler {
    link: Link,
    knuckle: Knuckle,
    gear: Gear,
    broken: bool,
}

impl Coupler {
    /// The knuckles of `ends` coupled with `knuckle`, its slack centred at their distance now, its shank of stiffness
    /// `shank`; its row is added to `world`.
    ///
    /// # Errors
    ///
    /// The world's refusal of the row, a body that is not in it, a shank that is not stiff, or two hitches at one
    /// point.
    pub fn new(
        world: &mut World,
        ends: [Hitch; 2],
        knuckle: Knuckle,
        shank: NewtonsPerMeter,
    ) -> Result<Self, JointError> {
        let k = shank.value();
        let [a, b] = ends;
        let pa = world.pose(a.body).ok_or(JointError::NoSuchBody)?.transform_point(a.point);
        let pb = world.pose(b.body).ok_or(JointError::NoSuchBody)?.transform_point(b.point);
        let e = (pb - pa).try_normalize().ok_or(JointError::BadExternalRow)?;
        if k.is_nan() || k <= 0.0 || !k.is_finite() {
            return Err(JointError::BadExternalRow);
        }
        let link = Link::new(world, ends, e, IDLE)?;
        let gear = Gear::new(knuckle.gear, knuckle.slack.value(), k, Ways::Both);
        Ok(Self { link, knuckle, gear, broken: false })
    }

    /// Sets the row for the coming step on the gear's branch, along the hitches' line as it stands. False where a
    /// vehicle is gone or the world refused it.
    pub fn prepare(&mut self, world: &mut World) -> bool {
        let Some([pa, pb]) = self.link.points(world) else { return false };
        let Some(e) = (pb - pa).try_normalize() else { return false };
        let Some(along) = self.link.along(world, e) else { return false };
        let kind = if self.broken { IDLE } else { self.gear.kind(along.x, along.rate, world.settings().step.value()) };
        self.link.set(world, &along.sides, kind)
    }

    /// After the step: the force, and the gear's closure and branch; a knuckle loaded past its shear breaks.
    pub fn finish(&mut self, world: &World) {
        if self.broken {
            return;
        }
        let force = self.link.force(world);
        if self.knuckle.shears(Newtons::new(force)) {
            self.broken = true;
            return;
        }
        let Some([pa, pb]) = self.link.points(world) else { return };
        let Some(e) = (pb - pa).try_normalize() else { return };
        let Some(along) = self.link.along(world, e) else { return };
        self.gear.read(force, along.x, along.rate);
    }

    /// The force along the coupler over the last step, positive pulling the vehicles together: none once it has sheared.
    #[must_use]
    pub fn pull(&self) -> Newtons {
        Newtons::new(if self.broken { 0.0 } else { -self.gear.force() })
    }

    /// The draft gear's closure: none once it has sheared and its spring has let go.
    #[must_use]
    pub fn closure(&self) -> Meters {
        Meters::new(if self.broken { 0.0 } else { self.gear.closure() })
    }

    /// Whether the knuckle has sheared.
    #[must_use]
    pub const fn broken(&self) -> bool {
        self.broken
    }
}
