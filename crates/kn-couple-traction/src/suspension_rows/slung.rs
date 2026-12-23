//! A coach's bogie springs: a body held to another at one point by springs and oil dampers along each of the first one's
//! axes, as rubber chevrons and a coil hold an axle box and a flexicoil or an air spring a coach's body.

use kn_math::DVec3;
use kn_physics::{ExternalRowId, JointError, World};
use kn_units::{Meters, Newtons};

use super::boxed::{Stands, sides, stands};
use super::{IDLE, about};
use crate::coupler_rows::Hitch;

/// A box or a body that has moved less than this since its rows were set, m, at less than this, m/s, leaves them as they are.
const STILL: (f64, f64) = (1e-6, 1e-4);

/// Whether what stood at `w` stands there still.
pub(super) fn still(s: Stands, w: Stands) -> bool {
    (s.at - w.at).length() < STILL.0 && (s.rate - w.rate).length() < STILL.1
}

/// Its rates along, up and across, N/m, and its dampers', N·s/m, each damper in series with the rubber it is bolted
/// through, N/m; none of a damper where that is nought.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rates {
    /// The springs'.
    pub springs: [f64; 3],
    /// The dampers'.
    pub dampers: [f64; 3],
    /// Their mounts'.
    pub mounts: [f64; 3],
}

/// One body sprung to another at a point.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Slung {
    /// Its rates.
    pub rates: Rates,
    over: Hitch,
    under: Hitch,
    rows: [ExternalRowId; 3],
    /// How far each damper's rubber is stretched, m.
    stretched: [f64; 3],
    /// Where the lower body stood and how fast it went as the rows were last set.
    set: Option<Stands>,
}

impl Slung {
    /// `rates` between the body `over` them, where the lower one's point stands with nothing on them, and the point of the
    /// body `under` them.
    ///
    /// # Errors
    ///
    /// Those of [`World::add_external_row`], and [`JointError::NoSuchBody`] for a body that is gone.
    pub fn new(world: &mut World, over: Hitch, under: Hitch, rates: Rates) -> Result<Self, JointError> {
        let s = stands(world, over, under).ok_or(JointError::NoSuchBody)?;
        let [x, y, z] = s.axes.map(|a| sides([over.body, under.body], a, s.point));
        let rows =
            [world.add_external_row(&x, IDLE)?, world.add_external_row(&y, IDLE)?, world.add_external_row(&z, IDLE)?];
        Ok(Self { rates, over, under, rows, stretched: [0.0; 3], set: None })
    }

    /// Sets it for a coming step. False where a body is gone or the world refused a row.
    pub fn prepare(&mut self, world: &mut World) -> bool {
        let Some(s) = stands(world, self.over, self.under) else { return false };
        if self.set.is_some_and(|w| still(s, w)) {
            return true;
        }
        let moved = self.set.map_or(DVec3::ZERO, |was| s.at - was.at);
        self.set = Some(s);
        let dt = world.settings().step.value();
        let mut fine = true;
        let Rates { springs, dampers, mounts } = self.rates;
        let parts = springs.into_iter().zip(dampers).zip(mounts).zip(&mut self.stretched);
        let moves = s.at.to_array().into_iter().zip(s.rate.to_array()).zip(moved.to_array()).zip(s.axes);
        for ((row, (((k, c), mount), stretched)), (((at, rate), moved), axis)) in
            self.rows.into_iter().zip(parts).zip(moves)
        {
            // A damper on its rubber: the rubber's pull is `m x` and the oil lets it go at `m x / c`. Taken to a step's end,
            // `x₁ = (x₀ + Δ) / (1 + m h / c)`, `Δ` the way its ends went in the step: gone for the last, and `v h` for the next.
            let (held, slope) = if c > 0.0 && mount > 0.0 {
                let eased = 1.0 + mount * dt / c;
                *stretched = (*stretched + moved) / eased;
                (mount * *stretched / eased, mount * dt / eased)
            } else {
                (0.0, 0.0)
            };
            let sides = sides([self.over.body, self.under.body], axis, s.point);
            // A point pressed up under its body is a body come down on it: the row goes the other way.
            fine &= world.set_external_row_sides(row, &sides)
                && world.set_external_row(row, about(k * at + held + slope * rate, (k, slope), -rate));
        }
        fine
    }

    /// How far its springs are pressed, as last set.
    #[must_use]
    pub fn pressed(&self) -> Meters {
        Meters::new(self.set.map_or(0.0, |s| s.at.y))
    }

    /// How far the lower body has gone along the upper one from where the springs stand, as last set.
    #[must_use]
    pub fn gone(&self) -> Meters {
        Meters::new(self.set.map_or(0.0, |s| s.at.x))
    }

    /// What it held along the upper body over the last step, pushing it back the way it moved on its springs positive.
    #[must_use]
    pub fn along(&self, world: &World) -> Newtons {
        let [along, _, _] = self.rows;
        Newtons::new(world.external_row_force(along).unwrap_or(0.0))
    }

    /// What it carried upright over the last step.
    #[must_use]
    pub fn load(&self, world: &World) -> Newtons {
        let [_, up, _] = self.rows;
        Newtons::new(world.external_row_force(up).unwrap_or(0.0))
    }
}
