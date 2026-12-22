//! The train as it is drawn: each body's box or cylinder, and where it is, near and while it is far.

use kn_implicit::{BodyState, Solver};
use kn_math::DVec3;
use kn_physics::{Pose, Shape};

use super::{COLUMNS, PER_WAGON, PITCH, Parked, RIM, ROWS, Train, WHEEL, real};
use crate::rig::{cuboid, cylinder};

/// A body to draw.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Drawn {
    /// Its place among the train's bodies, and whether it is a wheel or a piece that came away.
    pub(crate) k: usize,
    pub(crate) wheel: bool,
    pub(crate) piece: bool,
    /// The parts welded in it.
    pub(crate) parts: usize,
    pub(crate) shape: Shape,
    pub(crate) pose: Pose,
    /// Its worst weld at its last check, a share of steel's ultimate strength.
    pub(crate) worst: f64,
}

/// The parts of a whole chassis, and of a wheel.
const PLATE: usize = COLUMNS * ROWS;

/// A whole chassis's box, or a wheel's cylinder.
fn designed(wheel: bool) -> Shape {
    if wheel { cylinder(WHEEL.0, WHEEL.1) } else { cuboid(real(COLUMNS) * PITCH, PITCH, real(ROWS) * PITCH) }
}

impl Train {
    /// Its bodies as `solver` has them. A wagon that lost its end is drawn as long as it still is.
    pub(crate) fn drawn(&self, solver: &Solver) -> Vec<Drawn> {
        let wagons = self.leads.0 * self.leads.1 * PER_WAGON;
        let draw = |(k, b): (usize, &super::Body)| {
            let BodyState { at, turn, .. } = solver.body_state(b.implicit_id);
            let (piece, wheel) = (k >= wagons, k < wagons && !b.chassis);
            let parts = b.group.parts.len();
            // A part or two gone from its middle leaves its box: only its edges are looked at again.
            let whole = !piece && parts + ROWS > if wheel { RIM } else { PLATE };
            let (shape, off) = if whole {
                (designed(wheel), DVec3::ZERO)
            } else {
                let (shape, centre) = self.boxed(&b.group.parts);
                (shape, centre - b.origin)
            };
            let pose = Pose::new(at + turn * off, turn);
            Drawn { k, wheel, piece, parts, shape, pose, worst: b.worst }
        };
        self.bodies.iter().enumerate().map(draw).collect()
    }
}

impl Parked {
    /// Its bodies about its cab, its wagons drawn whole: it is far.
    pub(crate) fn drawn(&self) -> Vec<Drawn> {
        let draw = |(k, s): (usize, &BodyState)| {
            let wheel = k % PER_WAGON != 0;
            let (shape, pose) = (designed(wheel), Pose::new(s.at, s.turn));
            Drawn { k, wheel, piece: false, parts: if wheel { RIM } else { PLATE }, shape, pose, worst: 0.0 }
        };
        self.bodies.iter().enumerate().map(draw).collect()
    }
}
