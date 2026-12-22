//! Two buffer heads rubbing (`rail.md` §5.1): pressed together, they hold one another across the buffers' line up to the
//! friction their push gives them, and slide past it, which damps the yaw, the bounce and the roll of one vehicle beside
//! the next.
//!
//! The heads' faces lie square to the line, and each direction across it is a series row, the two on one friction circle
//! (`kn-constraint`'s series rows, as a tyre's). Before they slide the plungers and their casings bend: the rows give as
//! they do along the line, stiff beside any suspension, a choice of this design. The cap is the push of the step before.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, RowSide, World};

use super::link::Hitch;

/// One pair of heads' rows across their line.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Rub {
    bodies: [BodyId; 2],
    rows: [ExternalRowId; 2],
    stiffness: f64,
    friction: f64,
    /// The first row's direction, carried from step to step.
    side: DVec3,
    /// How far the heads are bent aside along each row.
    bend: [f64; 2],
}

impl Rub {
    /// `heads` on the line `e`, the plungers `stiffness` stiff and their faces' friction `friction`.
    pub(super) fn new(
        world: &mut World,
        heads: [Hitch; 2],
        e: DVec3,
        (stiffness, friction): (f64, f64),
    ) -> Result<Self, JointError> {
        let bodies = heads.map(|h| h.body);
        let mut points = [DVec3::ZERO; 2];
        for (p, h) in points.iter_mut().zip(heads) {
            *p = world.pose(h.body).ok_or(JointError::NoSuchBody)?.transform_point(h.point);
        }
        let side = e.any_orthonormal_vector();
        let at = (points[0] + points[1]) * 0.5;
        let mut row = |dir| world.add_external_row(&sides(bodies, at, dir), slide(stiffness, 0.0, 0.0));
        let rows = [row(side)?, row(e.cross(side))?];
        let [u, v] = rows;
        if !world.pair_external_rows(u, v) {
            return Err(JointError::BadExternalRow);
        }
        Ok(Self { bodies, rows, stiffness, friction, side, bend: [0.0; 2] })
    }

    /// Sets the rows for the coming step: the heads at `points` on the line `e`, pushing one another with `push`. False
    /// where a vehicle is gone or the world refused a row.
    pub(super) fn prepare(&mut self, world: &mut World, points: Option<[DVec3; 2]>, e: DVec3, push: f64) -> bool {
        let Some([a, b]) = points else { return false };
        // The first direction stays as near as it can to the last step's, so that the bend keeps its own.
        self.side = (self.side - e * self.side.dot(e)).try_normalize().unwrap_or_else(|| e.any_orthonormal_vector());
        let cap = self.friction * push.max(0.0);
        if cap <= 0.0 {
            self.bend = [0.0; 2];
        }
        let dirs = [self.side, e.cross(self.side)];
        self.rows.iter().zip(dirs).zip(self.bend).fold(true, |ok, ((&row, dir), bend)| {
            ok & (world.set_external_row_sides(row, &sides(self.bodies, (a + b) * 0.5, dir))
                && world.set_external_row(row, slide(self.stiffness, bend, cap)))
        })
    }

    /// After the step: how far the heads stand bent aside.
    pub(super) fn finish(&mut self, world: &World) {
        self.bend = self.rows.map(|row| world.external_row_position(row).unwrap_or(0.0));
    }
}

/// A row's push on the two bodies at `at`: the second along `dir`, the first against it.
fn sides([a, b]: [BodyId; 2], at: DVec3, dir: DVec3) -> [RowSide; 2] {
    [
        RowSide::Body { body: a, force: -dir, point: at, moment: DVec3::ZERO },
        RowSide::Body { body: b, force: dir, point: at, moment: DVec3::ZERO },
    ]
}

/// Heads bent `deflection` aside, holding up to `cap`.
fn slide(stiffness: f64, deflection: f64, cap: f64) -> ExternalKind {
    ExternalKind::Series { stiffness, damping: 0.0, deflection, tread: 0.0, drift: 0.0, cap }
}
