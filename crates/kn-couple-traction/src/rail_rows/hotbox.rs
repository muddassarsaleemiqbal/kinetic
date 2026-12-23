//! An axle box that runs hot (`rail.md` §4.5; [`kn_rail::hotbox`]): its bearing's drag on the axle, and what follows when the journal burns off in it.
//!
//! - **While it holds**, the bearing drags on the wheelset's hinge in its boxes with a bounded row: ten newton metres sound, some two or three thousand once it has seized.
//! - **Once the journal is off**, the box lets go of its axle ([`Boxed::break_off`]). The bogie's frame has nothing under that corner; what it carried goes to
//!   the boxes left, and the one at the axle's other end, outboard of its wheel, tips the axle over that wheel and lifts the bare end's flange out of its rail. The
//!   frame's corner comes down, with the box still hanging in it, until that lands on the sleepers and ploughs along them.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, RowSide, World};
use kn_rail::hotbox::{Bearing, State};
use kn_units::{Kelvin, Meters, MetersPerSecond, Newtons, RadiansPerSecond, Seconds};

use super::derail::{BALLAST, CRUSH, FRICTION, RAIL};
use super::wheelset::{IDLE_NORMAL, IDLE_SERIES, Rails, Wheelset};
use crate::Boxed;

/// How far under its middle a box ends, m (an estimate: a 130 mm journal's bearing of 0.24 m in its housing).
const UNDER: f64 = 0.2;

/// One axle box's bearing.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HotBox {
    /// The bearing.
    pub bearing: Bearing,
    drag: ExternalRowId,
    /// The bogie's frame, and its corner's rows on the sleepers: up, along and across.
    frame: BodyId,
    lands: [ExternalRowId; 3],
}

impl HotBox {
    /// `bearing` in the box `on` of `set`.
    ///
    /// # Errors
    ///
    /// Those of [`World::add_external_row`] and [`World::pair_external_rows`], and [`JointError::NoSuchBody`] for a frame that is gone.
    pub fn new(world: &mut World, (set, on): (&Wheelset, &Boxed), bearing: Bearing) -> Result<Self, JointError> {
        let frame = on.held().body;
        let point = world.pose(frame).ok_or(JointError::NoSuchBody)?.position;
        let still = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        let drag = world.add_external_row(&[RowSide::Joint { joint: set.axle.hinge, j: DVec3::X }], still)?;
        let side = |force| [RowSide::Body { body: frame, force, point, moment: DVec3::ZERO }];
        let up = world.add_external_row(&side(DVec3::Y), IDLE_NORMAL)?;
        let along = world.add_external_row(&side(DVec3::X), IDLE_SERIES)?;
        let across = world.add_external_row(&side(DVec3::Z), IDLE_SERIES)?;
        if !world.pair_external_rows(along, across) {
            return Err(JointError::BadExternalRow);
        }
        Ok(Self { bearing, drag, frame, lands: [up, along, across] })
    }

    /// Sets its rows for a coming step, after the wheelset's. False where a body is gone or the world refused a row.
    pub fn prepare(&mut self, world: &mut World, rails: &Rails<'_>, (set, on): (&mut Wheelset, &Boxed)) -> bool {
        let drag = self.bearing.drag(on.load(world)).value();
        if !on.broken_off() {
            return world.set_external_row(self.drag, ExternalKind::Bounded { cap: drag, slope: 0.0, rate: 0.0 });
        }
        let still = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        let (Some(pose), Some(centre)) = (world.pose(self.frame), world.pose(set.axle.body)) else { return false };
        let Some(u) = set.under(rails, centre.position) else { return false };
        let low = pose.transform_point(on.held().point) - u.up * UNDER;
        // The box stands on its own springs still, pressed up into the frame by as much as it is under the sleepers' tops.
        let pressed = -((low - u.point).dot(u.up) + RAIL);
        let coils = on.springs.up(Meters::new(pressed));
        let stiffness = coils.stiffness.clamp(1.0, BALLAST);
        let normal = ExternalKind::Compliant {
            stiffness,
            damping: if pressed > 0.0 { CRUSH.min(0.1 * stiffness) } else { 0.0 },
            position: if pressed > 0.0 { -coils.force / stiffness } else { -pressed },
            least: 0.0,
            most: f64::INFINITY,
        };
        let [up, along, across] = self.lands;
        let bears = world.external_row_force(up).unwrap_or(0.0).max(0.0);
        let slides = |world: &World, row| ExternalKind::Series {
            stiffness: BALLAST,
            damping: 0.0,
            deflection: if bears > 0.0 { world.external_row_position(row).unwrap_or(0.0) } else { 0.0 },
            tread: 0.0,
            drift: 0.0,
            cap: FRICTION * bears,
        };
        let side = |force| [RowSide::Body { body: self.frame, force, point: low, moment: DVec3::ZERO }];
        let (one, two) = (slides(world, along), slides(world, across));
        let rows = [(up, u.up, normal), (along, u.tangent, one), (across, u.lateral, two)];
        world.set_external_row(self.drag, still)
            && rows.into_iter().all(|(row, way, kind)| {
                world.set_external_row_sides(row, &side(way)) && world.set_external_row(row, kind)
            })
    }

    /// Runs the bearing on over the step taken, its heat `lapse` times as long, in `air`; hot steel `keeps` so much of its strength. Breaks the axle off in
    /// its box where the journal has burnt through. How it is.
    pub fn finish(
        &mut self,
        world: &World,
        (set, on): (&Wheelset, &mut Boxed),
        (air, lapse): (Kelvin, f64),
        keeps: impl Fn(Kelvin) -> f64,
    ) -> State {
        let (Some(pose), Some((v, spin))) = (world.pose(set.axle.body), world.velocity(set.axle.body)) else {
            return self.bearing.state();
        };
        let spin = RadiansPerSecond::new(spin.dot(pose.rotation * set.axle.axis));
        let load = if on.broken_off() { Newtons::new(0.0) } else { on.load(world) };
        let dt = Seconds::new(world.settings().step.value() * lapse);
        self.bearing.step((load, spin), (air, MetersPerSecond::new(v.length())), keeps, dt);
        if self.bearing.state() == State::Burnt && !on.broken_off() {
            on.break_off();
        }
        self.bearing.state()
    }

    /// What the frame's corner stands on the sleepers with, once it is down.
    #[must_use]
    pub fn down(&self, world: &World) -> Newtons {
        let [up, ..] = self.lands;
        Newtons::new(world.external_row_force(up).unwrap_or(0.0))
    }
}
