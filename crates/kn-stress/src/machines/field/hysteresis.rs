//! A tyre's radial damping, as the vehicle's stand-in for its carcass's hysteresis.
//!
//! `kn_couple_traction`'s tyre carries its load on its gas spring alone, undamped (its rows have no radial damper;
//! `tyres.md` §2.2). On a car the suspension's dampers take the body's bounce out; a tractor has no suspension on its
//! rear axle, so its chassis bounces and pitches on its tyres, and under draft its slip and its pitch feed each other
//! (power hop). A real tyre's carcass damps that by its
//! rubber's hysteresis. Until the tyre's rows carry it, each wheel here has a damper along the vertical against the
//! ground under it while its tyre touches: 10 % of critical on its spring at its rated load (an estimate; no public
//! measurement of these sizes' radial damping is cited). It never pulls the wheel down harder than its load.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, RowSide, World};
use kn_tyre::size::Generated;
use kn_units::Pascals;

/// The damping's share of critical.
const SHARE: f64 = 0.1;

/// A damper that holds nothing either way.
const IDLE: ExternalKind =
    ExternalKind::Compliant { stiffness: 1.0, damping: 0.0, position: 0.0, least: 0.0, most: 0.0 };

/// One wheel's radial damper.
pub struct Hysteresis {
    wheel: BodyId,
    row: ExternalRowId,
    damping: f64,
}

impl Hysteresis {
    /// The damper of `size` at `pressure` on `wheel`. `None` if the world refuses its row.
    pub fn new(world: &mut World, wheel: BodyId, size: &Generated, pressure: Pascals) -> Option<Self> {
        let pose = world.pose(wheel)?;
        let side = RowSide::Body { body: wheel, force: DVec3::Y, point: pose.position, moment: DVec3::ZERO };
        let idle = IDLE;
        let row = world.add_external_row(&[side], idle).ok()?;
        let g = -world.settings().gravity.y;
        let mass = size.rated.value() / g;
        let damping = 2.0 * SHARE * libm::sqrt(size.spring.stiffness(pressure) * mass);
        Some(Self { wheel, row, damping })
    }

    /// Sets it for the coming step: on while the tyre touches, carrying `load` (N), off while it is clear (`None`).
    pub fn prepare(&mut self, world: &mut World, load: Option<f64>) {
        let Some(pose) = world.pose(self.wheel) else { return };
        let side = RowSide::Body { body: self.wheel, force: DVec3::Y, point: pose.position, moment: DVec3::ZERO };
        let kind = match load {
            Some(load) => ExternalKind::Compliant {
                stiffness: 0.0,
                damping: self.damping,
                position: 0.0,
                least: -load,
                most: 1e9,
            },
            None => IDLE,
        };
        world.set_external_row_sides(self.row, &[side]);
        world.set_external_row(self.row, kind);
    }
}
