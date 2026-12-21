//! Two hitch points joined by one row along a line: where they are, how far apart and how fast they part.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalRowId, JointError, RowSide, World};

use super::gear::Set;

/// Where a coupler or a buffer is fixed to a vehicle.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Hitch {
    /// The vehicle.
    pub body: BodyId,
    /// The point in the body's own frame: a knuckle's pivot, a hook's eye, a buffer's head.
    pub point: DVec3,
}

/// Two hitches and their row.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Link {
    ends: [Hitch; 2],
    /// Their separation along the line at rest.
    rest: f64,
    row: ExternalRowId,
}

/// Where a link stands along a line: the row's sides, the separation past rest, and the rate the ends part at.
pub(super) struct Along {
    pub(super) sides: [RowSide; 2],
    pub(super) x: f64,
    pub(super) rate: f64,
}

impl Link {
    /// `ends` joined along `e` (from the first toward the second), at rest as they stand, their row set as `set` added to
    /// `world`.
    pub(super) fn new(world: &mut World, ends: [Hitch; 2], e: DVec3, set: Set) -> Result<Self, JointError> {
        let along = measure(world, ends, 0.0, e).ok_or(JointError::NoSuchBody)?;
        let row = world.add_external_row(&along.sides, set.kind)?;
        Ok(Self { ends, rest: along.x, row })
    }

    /// The hitches' points in the world.
    pub(super) fn points(&self, world: &World) -> Option<[DVec3; 2]> {
        points(world, self.ends)
    }

    /// The link along unit `e`, or `None` where a vehicle is gone.
    pub(super) fn along(&self, world: &World, e: DVec3) -> Option<Along> {
        measure(world, self.ends, self.rest, e)
    }

    /// Sets the row on `sides` as `kind` for the coming step, its force its mean over the step where `sprung`
    /// (`gear.rs`, [`Set`]). False where the world refused it.
    pub(super) fn set(&self, world: &mut World, sides: &[RowSide; 2], Set { kind, sprung }: Set) -> bool {
        world.set_external_row_sides(self.row, sides)
            && world.set_external_row(self.row, kind)
            && world.average_external_row(self.row, sprung)
    }

    /// The force the row's spring stands at after the last step, positive pushing the ends apart: what the gear's
    /// closure is read from, with the hitches where they stand.
    pub(super) fn force(&self, world: &World) -> f64 {
        world.compliant_row_force_now(self.row).unwrap_or(0.0)
    }
}

/// `ends`' points in the world.
fn points(world: &World, [a, b]: [Hitch; 2]) -> Option<[DVec3; 2]> {
    Some([world.pose(a.body)?.transform_point(a.point), world.pose(b.body)?.transform_point(b.point)])
}

/// `ends` along unit `e`, their separation measured past `rest`.
fn measure(world: &World, ends: [Hitch; 2], rest: f64, e: DVec3) -> Option<Along> {
    let [pa, pb] = points(world, ends)?;
    let [a, b] = ends;
    let at = |hitch: Hitch, p: DVec3| {
        let (pose, (v, w)) = (world.pose(hitch.body)?, world.velocity(hitch.body)?);
        Some(v + w.cross(p - pose.position))
    };
    let rate = (at(b, pb)? - at(a, pa)?).dot(e);
    let sides = [
        RowSide::Body { body: a.body, force: -e, point: pa, moment: DVec3::ZERO },
        RowSide::Body { body: b.body, force: e, point: pb, moment: DVec3::ZERO },
    ];
    Some(Along { sides, x: (pb - pa).dot(e) - rest, rate })
}
