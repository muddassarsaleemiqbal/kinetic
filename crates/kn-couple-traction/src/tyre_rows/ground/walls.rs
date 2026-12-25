//! The walls of the rut a tyre stands in, which hold it from the side (`terrain.md` §3.4, lateral bulldozing): to slide out
//! of it the sunk part of its sidewall has to push a passive wedge of the bank up in front of it, over and above the shear under its
//! tread. Yoshida and Ishigami ("Steering characteristics of a rigid wheel for exploration on loose soil", *Proc. IEEE/RSJ IROS*, 2004)
//! add Hegedus's bulldozing resistance to the shear so, `F_y = F_s + F_b`, and find a wheel steered up to 16° across loose
//! soil by it. It is what keeps a car in its ruts, and lets a sunk front wheel steer like a rudder.
//!
//! The wedge is `kn_terrain_contact::bulldozing`'s, `c z K_pc + ½ γ z² K_pγ` a metre. The sidewall stands `z(x) = z₀ − x² / 2r` deep
//! at `x` from its middle, a parabola for the round tyre, so over the chord `2 √(2 r z₀)` it is in the ground for, the first
//! term counts two thirds of its middle's and the second eight fifteenths.

use kn_math::DVec3;
use kn_physics::{Burden, ExternalKind, RowSide, World};
use kn_terrain_contact::{PatchSample, passive_coefficients};
use kn_units::{Meters, Newtons};

use super::GroundTyre;

/// Walls lower than this hold nothing worth a row, m: a tread's own shoulder rides over them.
const LEAST: f64 = 5e-3;

/// What a bank of the soil under `sample` holds a wheel of `radius` by from the side, sunk `deep` beside it.
#[must_use]
pub(super) fn holds(sample: &PatchSample, radius: Meters, deep: Meters) -> Newtons {
    let (r, z) = (radius.value(), deep.value().min(radius.value()));
    if z.is_nan() || z <= 0.0 {
        return Newtons::new(0.0);
    }
    let (kpc, kpg) = passive_coefficients(sample.shear.friction);
    let chord = 2.0 * libm::sqrt(2.0 * r * z);
    let cohesive = sample.shear.cohesion.value() * z * kpc * 2.0 / 3.0;
    let frictional = 0.5 * sample.bearing.unit_weight.value() * z * z * kpg * 8.0 / 15.0;
    Newtons::new(chord * (cohesive + frictional))
}

impl GroundTyre {
    /// Whether the rut's walls may want a row on the wheel that is not there yet ([`Self::walled`]).
    pub(super) fn wants_walls(&self, sample: &PatchSample, depth: f64) -> bool {
        self.walls.is_none() && sample.side_rut_left.value().max(sample.side_rut_right.value()).min(depth) > LEAST
    }

    /// Sets the row of the rut's walls on the wheel, its heading's `right` a level unit vector: the one it moves towards holds it by what
    /// it can, `depth` metres sunk under the ground as it first lay. False if the world refused.
    pub(super) fn walled(&mut self, world: &mut impl Burden, sample: &PatchSample, right: DVec3, depth: f64) -> bool {
        let wheel = self.tyre.wheel;
        let (Some(pose), Some((v, _))) = (world.pose(wheel), world.velocity(wheel)) else { return false };
        let wall = if v.dot(right) > 0.0 { sample.side_rut_right } else { sample.side_rut_left };
        let deep = wall.value().min(depth);
        let cap = if deep > LEAST && self.tyre.state.touching {
            holds(sample, self.tyre.size.free, Meters::new(deep)).value()
        } else {
            0.0
        };
        if cap <= 0.0 && self.walls.is_none() {
            return true;
        }
        // The wedge pushes back a third of the way up the wall.
        let low = DVec3::Y * (deep.max(0.0) / 3.0 - self.tyre.size.free.value());
        let side = [RowSide::Body { body: wheel, force: right, point: pose.position, moment: low.cross(right) }];
        let kind = ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 };
        if self.walls.is_none() {
            self.walls = world.whole().and_then(|world| world.add_external_row(&side, kind).ok());
        }
        self.walls.is_some_and(|row| world.set_external_row_sides(row, &side) && world.set_external_row(row, kind))
    }

    /// The force its rut's walls held it by over the last step, along its right.
    #[must_use]
    pub fn walls(&self, world: &World) -> Newtons {
        Newtons::new(self.walls.and_then(|row| world.external_row_force(row)).unwrap_or(0.0))
    }
}

#[cfg(test)]
mod tests;
